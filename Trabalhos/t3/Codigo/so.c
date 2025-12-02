
#include "so.h"
#include "cpu.h"
#include "dispositivos.h"
#include "err.h"
#include "irq.h"
#include "memoria.h"
#include "programa.h"
#include "tabpag.h"
#include "instrucao.h"

#include <stdlib.h>
#include <stdbool.h>


// ---------------------------------------------------------------------
// CONSTANTES E TIPOS {{{1
// ---------------------------------------------------------------------

// intervalo entre interrupções do relógio
#define INTERVALO_INTERRUPCAO 50   // em instruções executadas

// Não tem processos nem memória virtual, mas é preciso usar a paginação,
//   pelo menos para implementar relocação, já que os programas estão sendo
//   todos montados para serem executados no endereço 0 e o endereço 0
//   físico é usado pelo hardware nas interrupções.
// Os programas estão sendo carregados no início de um quadro, e usam quantos
//   quadros forem necessárias. Para isso a variável quadro_livre contém
//   o número do primeiro quadro da memória principal que ainda não foi usado.
//   Na carga do processo, a tabela de páginas (deveria ter uma por processo,
//   mas não tem processo) é alterada para que o endereço virtual 0 resulte
//   no quadro onde o programa foi carregado. Com isso, o programa carregado
//   é acessível, mas o acesso ao anterior é perdido.

// t3: a interface de algumas funções que manipulam memória teve que ser alterada,
//   para incluir o processo ao qual elas se referem. Para isso, é necessário um
//   tipo de dados para identificar um processo. Neste código, não tem processos
//   implementados, e não tem um tipo para isso. Foi usado o tipo int.
//   É necessário também um valor para representar um processo inexistente.
//   Foi usado o valor -1. Altere para o seu tipo, ou substitua os usos de
//   processo_t e NENHUM_PROCESSO para o seu tipo.
//   ALGUM_PROCESSO serve para representar um processo que não é NENHUM. Só tem
//   algum sentido enquanto não tem implementação de processos.
typedef int processo_t;
#define NENHUM_PROCESSO -1
#define ALGUM_PROCESSO 0

struct so_t {
  cpu_t *cpu;
  mem_t *mem;
  mmu_t *mmu;
  es_t *es;
  console_t *console;
  bool erro_interno;
  mem_t *mem_sec; /* memória secundária (swap) */

  int regA, regX, regPC, regERRO, regComplemento; // cópia do estado da CPU
  // t2: tabela de processos, processo corrente, pendências, etc
  // tabela de processos (T2 compatibility)
  proc_t processos[SO_MAX_PROCESSOS];
  int pid_serial_next;
  int idx_corrente; // índice do processo corrente (-1 se nenhum)
  int fila[SO_MAX_PROCESSOS];
  int fila_head;
  int fila_tail;
  int fila_count;
  int quantum;
  int quantum_restante;
  int scheduler_mode; // SCHED_RR ou SCHED_PRIO
  /* métricas do sistema */
  int total_proc_criados;
  long long tick_count;
  long long instr_count;
  long long idle_instr;
  int interrupts_count[64];
  int total_preempcoes;
  int init_pid;
  int diag_buf_pid[32];
  int diag_buf_pc[32];
  int diag_buf_next;

  // primeiro quadro da memória que está livre (quadros anteriores estão ocupados)
  // t3: com memória virtual, o controle de memória livre e ocupada deve ser mais
  //     completo que isso
  int quadro_livre;
  // uma tabela de páginas para poder usar a MMU
  // t3: com processos, não tem esta tabela global, tem que ter uma para
  //     cada processo
  tabpag_t *tabpag_global;
  /* métricas de memória virtual (T3) */
  int page_faults;
  int swap_ins;
  int swap_outs;
  int frames_allocated;
  int frames_free;
  /* dados do swap */
  int swap_slots;
  int *swap_owner_pid;      /* array [swap_slots] pid do proprietário (0 => livre) */
  int *swap_owner_pagina;   /* array [swap_slots] página do proprietário */
  /* gerenciamento de quadros */
  int total_frames;
  int *frame_owner_pid;     /* array [total_frames] pid do proprietário (0 => livre) */
  int *frame_owner_pagina;  /* array [total_frames] página do proprietário */
  int *fila_quadros;        /* FIFO array [total_frames] de índices de quadros */
  int frames_fifo_head;
  int frames_fifo_tail;
  int frames_fifo_count;
};


// função de tratamento de interrupção (entrada no SO)
static int so_trata_interrupcao(void *argC, int reg_A);

// funções auxiliares
// no t3, foi adicionado o 'processo' aos argumentos dessas funções 
// carrega o programa contido no arquivo para memória virtual de um processo
// retorna o endereço virtual inicial de execução
static int so_carrega_programa(so_t *self, processo_t processo,
                               char *nome_do_executavel);
// copia para str da memória do processo, até copiar um 0 (retorna true) ou tam bytes
static bool so_copia_str_do_processo(so_t *self, int tam, char str[tam],
                                     int end_virt, processo_t processo);
// protótipos adicionais (T2 helpers)
static void so_imprime_relatorio(so_t *self);
static void enqueue_proc(so_t *self, int idx);
static int dequeue_proc(so_t *self);
// protótipos para helpers de VM/quadros
static err_t so_swap_out_pagina(so_t *self, int pid, int pagina, int quadro);
static err_t so_swap_in_pagina(so_t *self, int pid, int pagina, int quadro);
static int so_aloca_quadro(so_t *self);
static void so_enfileira_quadro(so_t *self, int quadro);


// ---------------------------------------------------------------------
// CRIAÇÃO {{{1
// ---------------------------------------------------------------------

so_t *so_cria(cpu_t *cpu, mem_t *mem, mmu_t *mmu,
              es_t *es, console_t *console)
{
  so_t *self = malloc(sizeof(*self));
  if (self == NULL) return NULL;

  self->cpu = cpu;
  self->mem = mem;
  self->mmu = mmu;
  self->es = es;
  self->console = console;
  self->erro_interno = false;

  /* cria memória secundária (swap) com o mesmo tamanho da memória principal */
  self->mem_sec = mem_cria(mem_tam(mem));

  /* inicializa estruturas de swap (slots) */
  if (self->mem_sec != NULL) {
    self->swap_slots = mem_tam(self->mem_sec) / TAM_PAGINA;
    if (self->swap_slots < 0) self->swap_slots = 0;
    if (self->swap_slots > 0) {
      self->swap_owner_pid = malloc(sizeof(int) * self->swap_slots);
      self->swap_owner_pagina = malloc(sizeof(int) * self->swap_slots);
      if (self->swap_owner_pid == NULL || self->swap_owner_pagina == NULL) {
        console_printf("SO: erro de alocacao das estruturas de swap");
        self->erro_interno = true;
        return self;
      }
      for (int i = 0; i < self->swap_slots; i++) { self->swap_owner_pid[i] = 0; self->swap_owner_pagina[i] = -1; }
    } else {
      self->swap_owner_pid = NULL;
      self->swap_owner_pagina = NULL;
    }
  } else {
    self->swap_slots = 0;
    self->swap_owner_pid = NULL;
    self->swap_owner_pagina = NULL;
  }

  /* inicializa estruturas de frames/eviccao */
  self->total_frames = mem_tam(mem) / TAM_PAGINA;
  if (self->total_frames < 0) self->total_frames = 0;
  if (self->total_frames > 0) {
    self->frame_owner_pid = malloc(sizeof(int) * self->total_frames);
    self->frame_owner_pagina = malloc(sizeof(int) * self->total_frames);
    self->fila_quadros = malloc(sizeof(int) * self->total_frames);
    if (self->frame_owner_pid == NULL || self->frame_owner_pagina == NULL || self->fila_quadros == NULL) {
      console_printf("SO: erro de alocacao de estruturas de gerenciamento de quadros");
      self->erro_interno = true;
      return self;
    }
    for (int i = 0; i < self->total_frames; i++) { self->frame_owner_pid[i] = 0; self->frame_owner_pagina[i] = -1; }
    self->frames_fifo_head = 0;
    self->frames_fifo_tail = 0;
    self->frames_fifo_count = 0;
  } else {
    self->frame_owner_pid = NULL;
    self->frame_owner_pagina = NULL;
    self->fila_quadros = NULL;
    self->frames_fifo_head = self->frames_fifo_tail = self->frames_fifo_count = 0;
  }

  // quando a CPU executar uma instrução CHAMAC, deve chamar a função
  //   so_trata_interrupcao, com primeiro argumento um ptr para o SO
  cpu_define_chamaC(self->cpu, so_trata_interrupcao, self);

  // inicializa a tabela de páginas global, e entrega ela para a MMU
  // t3: com processos, essa tabela não existiria, teria uma por processo, que
  //     deve ser colocada na MMU quando o processo é despachado para execução
  self->tabpag_global = tabpag_cria();
  mmu_define_tabpag(self->mmu, self->tabpag_global);

  /* inicializa a tabela de processos (T2 behaviors) */
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
    self->processos[i].pid = 0;
    self->processos[i].estado = PROC_MORTO;
    self->processos[i].regA = 0;
    self->processos[i].regPC = 0;
    self->processos[i].regX = 0;
    self->processos[i].regERRO = ERR_OK;
    self->processos[i].dev_entrada = D_TERM_A + i * 4 + TERM_TECLADO;
    self->processos[i].dev_saida = D_TERM_A + i * 4 + TERM_TELA;
    self->processos[i].waiting_pid = 0;
    self->processos[i].pending_es_op = 0;
    self->processos[i].pending_es_data = 0;
    self->processos[i].in_queue = 0;
    self->processos[i].prio = 0.5;
    self->processos[i].quantum = 0;
    self->processos[i].created_tick = 0;
    self->processos[i].end_tick = 0;
    self->processos[i].num_preempcoes = 0;
    self->processos[i].entries_pronto = 0;
    self->processos[i].entries_bloqueado = 0;
    self->processos[i].entries_exec = 0;
    self->processos[i].time_pronto = 0;
    self->processos[i].time_bloqueado = 0;
    self->processos[i].time_exec = 0;
    self->processos[i].last_state_tick = 0;
    self->processos[i].last_scheduled_tick = 0;
    self->processos[i].last_unblock_tick = 0;
    self->processos[i].response_time_accum = 0;
    self->processos[i].response_count = 0;
  }
  self->pid_serial_next = 1;
  self->idx_corrente = -1;
  self->fila_head = 0;
  self->fila_tail = 0;
  self->fila_count = 0;
  self->quantum = 2;
  self->quantum_restante = self->quantum;
  self->scheduler_mode = SCHED_RR;
  self->total_proc_criados = 0;
  self->tick_count = 0;
  self->instr_count = 0;
  self->idle_instr = 0;
  for (int i = 0; i < 64; i++) self->interrupts_count[i] = 0;
  self->total_preempcoes = 0;
  self->init_pid = 0;
  for (int i = 0; i < 32; i++) { self->diag_buf_pid[i] = -1; self->diag_buf_pc[i] = -1; }
  self->diag_buf_next = 0;
  /*metricas da memória virtual  */
  self->page_faults = 0;
  self->swap_ins = 0;
  self->swap_outs = 0;
  self->frames_allocated = 0;
  self->frames_free = mem_tam(mem) / TAM_PAGINA; /* provisorio, refina no reset */

  return self;
}

void so_destroi(so_t *self)
{
  cpu_define_chamaC(self->cpu, NULL, NULL);
// destruir qualquer tabela de páginas por processo
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
    if (self->processos[i].tabpag != NULL) { tabpag_destroi(self->processos[i].tabpag); self->processos[i].tabpag = NULL; }
  }
  if (self->tabpag_global != NULL) { tabpag_destroi(self->tabpag_global); self->tabpag_global = NULL; }
  if (self->mmu != NULL) mmu_define_tabpag(self->mmu, NULL);
  if (self->mem_sec != NULL) { mem_destroi(self->mem_sec); self->mem_sec = NULL; }
  if (self->swap_owner_pid != NULL) { free(self->swap_owner_pid); self->swap_owner_pid = NULL; }
  if (self->swap_owner_pagina != NULL) { free(self->swap_owner_pagina); self->swap_owner_pagina = NULL; }
  if (self->frame_owner_pid != NULL) { free(self->frame_owner_pid); self->frame_owner_pid = NULL; }
  if (self->frame_owner_pagina != NULL) { free(self->frame_owner_pagina); self->frame_owner_pagina = NULL; }
  if (self->fila_quadros != NULL) { free(self->fila_quadros); self->fila_quadros = NULL; }
  free(self);
}


// ---------------------------------------------------------------------
// TRATAMENTO DE INTERRUPÇÃO {{{1
// ---------------------------------------------------------------------

// funções auxiliares para o tratamento de interrupção
static void so_salva_estado_da_cpu(so_t *self);
static void so_trata_irq(so_t *self, int irq);
static void so_trata_pendencias(so_t *self);
static void so_escalona(so_t *self);
static int so_despacha(so_t *self);

// função a ser chamada pela CPU quando executa a instrução CHAMAC, no tratador de
//   interrupção em assembly
// essa é a única forma de entrada no SO depois da inicialização
// na inicialização do SO, a CPU foi programada para chamar esta função para executar
//   a instrução CHAMAC
// a instrução CHAMAC só deve ser executada pelo tratador de interrupção
//
// o primeiro argumento é um ponteiro para o SO, o segundo é a identificação
//   da interrupção
// o valor retornado por esta função é colocado no registrador A, e pode ser
//   testado pelo código que está após o CHAMAC. No tratador de interrupção em
//   assembly esse valor é usado para decidir se a CPU deve retornar da interrupção
//   (e executar o código de usuário) ou executar PARA e ficar suspensa até receber
//   outra interrupção
static int so_trata_interrupcao(void *argC, int reg_A)
{
  so_t *self = argC;
  irq_t irq = reg_A;
  // esse print polui bastante, recomendo tirar quando estiver com mais confiança
  console_printf("SO: recebi IRQ %d (%s)", irq, irq_nome(irq));
  // salva o estado da cpu no descritor do processo que foi interrompido
  so_salva_estado_da_cpu(self);
  // faz o atendimento da interrupção
  so_trata_irq(self, irq);
  // faz o processamento independente da interrupção
  so_trata_pendencias(self);
  // escolhe o próximo processo a executar
  so_escalona(self);
  // recupera o estado do processo escolhido
  return so_despacha(self);
}

static void so_salva_estado_da_cpu(so_t *self)
{
  // t2: salva os registradores que compõem o estado da cpu no descritor do
  //   processo corrente. os valores dos registradores foram colocados pela
  //   CPU na memória, nos endereços CPU_END_PC etc. O registrador X foi salvo
  //   pelo tratador de interrupção (ver trata_irq.asm) no endereço 59
  // se não houver processo corrente, salva nos campos temporários do SO
  if (self->idx_corrente == -1) {
    if (mem_le(self->mem, CPU_END_A, &self->regA) != ERR_OK
        || mem_le(self->mem, CPU_END_PC, &self->regPC) != ERR_OK
        || mem_le(self->mem, CPU_END_erro, &self->regERRO) != ERR_OK
        || mem_le(self->mem, CPU_END_complemento, &self->regComplemento) != ERR_OK
        || mem_le(self->mem, 59, &self->regX)) {
      console_printf("SO: erro na leitura dos registradores");
      self->erro_interno = true;
    }
    return;
  }

  // há um processo corrente: grava os registradores no descritor do processo
  proc_t *pr = &self->processos[self->idx_corrente];
  if (mem_le(self->mem, CPU_END_A, &pr->regA) != ERR_OK
      || mem_le(self->mem, CPU_END_PC, &pr->regPC) != ERR_OK
      || mem_le(self->mem, CPU_END_erro, &pr->regERRO) != ERR_OK
      || mem_le(self->mem, CPU_END_complemento, &pr->regComplemento) != ERR_OK
      || mem_le(self->mem, 59, &pr->regX) != ERR_OK) {
    console_printf("SO: erro na leitura dos registradores para o processo");
    self->erro_interno = true;
  }
}

static void so_trata_pendencias(so_t *self)
{
  // trata pendências de E/S e acorda processos esperando outros pids
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
    proc_t *pr = &self->processos[i];
    if (pr->pending_es_op == 0) continue;

    if (pr->pending_es_op == 1) {
      int dev_ok = pr->dev_entrada + (TERM_TECLADO_OK - TERM_TECLADO);
      int estado;
      if (es_le(self->es, dev_ok, &estado) != ERR_OK) {
        console_printf("SO: problema no acesso ao estado do dispositivo (pendente LE)");
        self->erro_interno = true;
        continue;
      }
      if (estado == 0) continue;
      int dado;
      if (es_le(self->es, pr->dev_entrada, &dado) != ERR_OK) {
        console_printf("SO: problema na leitura do dispositivo (pendente LE)");
        self->erro_interno = true;
        continue;
      }
      pr->regA = dado;
      pr->pending_es_op = 0;
      pr->pending_es_data = 0;
      if (pr->estado == PROC_BLOQUEADO) {
        int delta = (int)(self->tick_count - pr->last_state_tick);
        if (delta > 0) pr->time_bloqueado += (long long)delta * INTERVALO_INTERRUPCAO;
        pr->estado = PROC_PRONTO;
        pr->entries_pronto++;
        pr->last_state_tick = (int)self->tick_count;
        pr->last_unblock_tick = (int)self->tick_count;
        enqueue_proc(self, i);
      }
    } else if (pr->pending_es_op == 2) {
      int dev_ok = pr->dev_saida + (TERM_TELA_OK - TERM_TELA);
      int estado;
      if (es_le(self->es, dev_ok, &estado) != ERR_OK) {
        console_printf("SO: problema no acesso ao estado do dispositivo (pendente ESCR)");
        self->erro_interno = true;
        continue;
      }
      if (estado == 0) continue;
      int dado = pr->pending_es_data;
      if (es_escreve(self->es, pr->dev_saida, dado) != ERR_OK) {
        console_printf("SO: problema na escrita do dispositivo (pendente ESCR)");
        self->erro_interno = true;
        continue;
      }
      pr->regA = 0;
      pr->pending_es_op = 0;
      pr->pending_es_data = 0;
      if (pr->estado == PROC_BLOQUEADO) {
        int delta = (int)(self->tick_count - pr->last_state_tick);
        if (delta > 0) pr->time_bloqueado += (long long)delta * INTERVALO_INTERRUPCAO;
        pr->estado = PROC_PRONTO;
        pr->entries_pronto++;
        pr->last_state_tick = (int)self->tick_count;
        pr->last_unblock_tick = (int)self->tick_count;
        enqueue_proc(self, i);
      }
    }
  }

  // acorda processos que estavam esperando a morte de outro processo
  for (int j = 0; j < SO_MAX_PROCESSOS; j++) {
    proc_t *pw = &self->processos[j];
    int target_pid = pw->waiting_pid;
    if (target_pid == 0) continue;

    bool target_alive = false;
    for (int k = 0; k < SO_MAX_PROCESSOS; k++) {
      proc_t *pt = &self->processos[k];
      if (pt->pid == target_pid && pt->estado != PROC_MORTO) { target_alive = true; break; }
    }

    if (!target_alive) {
      /* o processo que era esperado morreu (ou não existe): acordar o waiter */
      pw->waiting_pid = 0;
      if (pw->estado == PROC_BLOQUEADO) {
        pw->estado = PROC_PRONTO;
        enqueue_proc(self, j);
      }
      pw->regA = 0;
    }
  }
}

static void so_escalona(so_t *self)
{
  // escalonamento estilo T2: se o processo atual ainda estiver EXECUTANDO, mantem
  if (self->idx_corrente != -1) {
    proc_t *cur = &self->processos[self->idx_corrente];
    if (cur->estado == PROC_EXECUTANDO) return;
  }

  int novo_idx = -1;
  if (self->scheduler_mode == SCHED_RR) {
    novo_idx = dequeue_proc(self);
    if (novo_idx == -1) { self->idx_corrente = -1; return; }
  } else {
    double best_prio = 1e9;
    for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
      if (self->processos[i].estado == PROC_PRONTO) {
        double p = self->processos[i].prio;
        if (p < best_prio) { best_prio = p; novo_idx = i; }
      }
    }
    if (novo_idx == -1) { self->idx_corrente = -1; return; }
  }

  self->processos[novo_idx].estado = PROC_EXECUTANDO;
  proc_t *pr = &self->processos[novo_idx];
  if (pr->last_state_tick > 0) {
    int delta = (int)(self->tick_count - pr->last_state_tick);
    if (delta > 0) pr->time_pronto += (long long)delta * INTERVALO_INTERRUPCAO;
  }
  pr->entries_exec++;
  pr->last_scheduled_tick = (int)self->tick_count;
  pr->last_state_tick = (int)self->tick_count;
  self->idx_corrente = novo_idx;
  self->quantum_restante = pr->quantum;
}

static int so_despacha(so_t *self)
{
  // t2: se houver processo corrente, coloca o estado desse processo onde ele
  //   será recuperado pela CPU (em CPU_END_PC etc e 59) e retorna 0,
  //   senão retorna 1
  // o valor retornado será o valor de retorno de CHAMAC, e será colocado no 
  //   registrador A para o tratador de interrupção (ver trata_irq.asm).
  if (self->idx_corrente == -1) {
    if (mem_escreve(self->mem, CPU_END_A, self->regA) != ERR_OK
        || mem_escreve(self->mem, CPU_END_PC, self->regPC) != ERR_OK
        || mem_escreve(self->mem, CPU_END_erro, self->regERRO) != ERR_OK
        || mem_escreve(self->mem, 59, self->regX) != ERR_OK) {
      console_printf("SO: erro na escrita dos registradores");
      self->erro_interno = true;
    }
    /* garantir que a MMU use uma tabela de paginas segura/global quando
       nenhum processo estiver em execucao */
    if (self->mmu != NULL) mmu_define_tabpag(self->mmu, self->tabpag_global);
  } else {
    proc_t *pr = &self->processos[self->idx_corrente];
    /* ativar a tabela de paginas do processo despachado para que os
       acessos à memoria usem-na */
    if (self->mmu != NULL) mmu_define_tabpag(self->mmu, pr->tabpag);
    if (mem_escreve(self->mem, CPU_END_A, pr->regA) != ERR_OK
        || mem_escreve(self->mem, CPU_END_PC, pr->regPC) != ERR_OK
        || mem_escreve(self->mem, CPU_END_erro, pr->regERRO) != ERR_OK
        || mem_escreve(self->mem, 59, pr->regX) != ERR_OK) {
      console_printf("SO: erro na escrita dos registradores do processo");
      self->erro_interno = true;
    }
  }
  /* validação: verifica se a página do PC está traduzida antes de retornar */
  if (self->idx_corrente != -1 && self->mmu != NULL) {
    proc_t *pr = &self->processos[self->idx_corrente];
    int pagina_pc = pr->regPC / TAM_PAGINA;
    int q;
    err_t t = tabpag_traduz(pr->tabpag, pagina_pc, &q);
    if (t != ERR_OK) {
      console_printf("SO-DIAG: despacha encontrou PC em pagina nao mapeada pid=%d pc=%d pag=%d", pr->pid, pr->regPC, pagina_pc);
      self->erro_interno = true;
      return 1; /* pede que CPU suspenda */
    }
  }
    if (self->erro_interno) return 1;
    /* Se não há processo corrente, pedir que a CPU suspenda (PARA)
      em vez de retornar para execução de usuário, evitando loop ocupado */
    if (self->idx_corrente == -1) return 1;
    return 0;
}

// relatório final (T2)
static void so_imprime_relatorio(so_t *self)
{
  console_printf("SO: ===== RELATÓRIO FINAL =====");
  console_printf("SO: ticks=%lld instr=%lld idle_instr=%lld", self->tick_count, self->instr_count, self->idle_instr);
  console_printf("SO: total_proc_criados=%d total_preempcoes=%d", self->total_proc_criados, self->total_preempcoes);
  console_printf("SO: memory metrics: page_faults=%d swap_ins=%d swap_outs=%d frames_alloc=%d frames_free=%d",
                 self->page_faults, self->swap_ins, self->swap_outs, self->frames_allocated, self->frames_free);
  for (int irq = 0; irq < 64; irq++) {
    if (self->interrupts_count[irq] != 0) console_printf("SO: irq %d => %d", irq, self->interrupts_count[irq]);
  }
  console_printf("SO: detalhes por processo:");
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
    proc_t *pr = &self->processos[i];
    if (pr->pid == 0) continue;
    long long avg_response = 0;
    if (pr->response_count > 0) avg_response = pr->response_time_accum / pr->response_count;
    console_printf("PROC pid=%d estado=%d criado_tick=%d fim_tick=%d exec_instr=%lld pronto_instr=%lld bloqueado_instr=%lld preempcoes=%d prio=%.3f entries_exec=%d entries_pronto=%d entries_bloq=%d resp_avg=%lld",
                   pr->pid, pr->estado, pr->created_tick, pr->end_tick, pr->time_exec, pr->time_pronto, pr->time_bloqueado, pr->num_preempcoes, pr->prio, pr->entries_exec, pr->entries_pronto, pr->entries_bloqueado, avg_response);
  }
  console_printf("SO: ===== FIM DO RELATÓRIO =====");
}


// fila helpers
static void enqueue_proc(so_t *self, int idx)
{
  if (idx < 0 || idx >= SO_MAX_PROCESSOS) return;
  proc_t *pr = &self->processos[idx];
  if (pr->in_queue) return;
  if (self->fila_count >= SO_MAX_PROCESSOS) { console_printf("SO: fila cheia, não é possível enfileirar processo %d", pr->pid); return; }
  self->fila[self->fila_tail] = idx;
  self->fila_tail = (self->fila_tail + 1) % SO_MAX_PROCESSOS;
  self->fila_count++;
  pr->in_queue = 1;
}

static int dequeue_proc(so_t *self)
{
  while (self->fila_count > 0) {
    int idx = self->fila[self->fila_head];
    self->fila_head = (self->fila_head + 1) % SO_MAX_PROCESSOS;
    self->fila_count--;
    self->processos[idx].in_queue = 0;
    if (self->processos[idx].estado == PROC_PRONTO) return idx;
  }
  return -1;
}


// ---------------------------------------------------------------------
// TRATAMENTO DE UMA IRQ {{{1
// ---------------------------------------------------------------------

// funções auxiliares para tratar cada tipo de interrupção
static void so_trata_reset(so_t *self);
static void so_trata_irq_chamada_sistema(so_t *self);
static void so_trata_irq_err_cpu(so_t *self);
static void so_trata_irq_relogio(so_t *self);
static void so_trata_irq_desconhecida(so_t *self, int irq);

static void so_trata_irq(so_t *self, int irq)
{
  // verifica o tipo de interrupção que está acontecendo, e atende de acordo
  switch (irq) {
    case IRQ_RESET:
      so_trata_reset(self);
      break;
    case IRQ_SISTEMA:
      so_trata_irq_chamada_sistema(self);
      break;
    case IRQ_ERR_CPU:
      so_trata_irq_err_cpu(self);
      break;
    case IRQ_RELOGIO:
      so_trata_irq_relogio(self);
      break;
    default:
      so_trata_irq_desconhecida(self, irq);
  }
}

// chamada uma única vez, quando a CPU inicializa
static void so_trata_reset(so_t *self)
{
  // coloca o tratador de interrupção na memória
  // quando a CPU aceita uma interrupção, passa para modo supervisor,
  //   salva seu estado à partir do endereço CPU_END_PC, e desvia para o
  //   endereço CPU_END_TRATADOR
  // colocamos no endereço CPU_END_TRATADOR o programa de tratamento
  //   de interrupção (escrito em asm). esse programa deve conter a
  //   instrução CHAMAC, que vai chamar so_trata_interrupcao (como
  //   foi definido na inicialização do SO)
  int ender = so_carrega_programa(self, NENHUM_PROCESSO, "trata_int.maq");
  if (ender != CPU_END_TRATADOR) {
    console_printf("SO: problema na carga do programa de tratamento de interrupção");
    self->erro_interno = true;
  }

  // programa o relógio para gerar uma interrupção após INTERVALO_INTERRUPCAO
  if (es_escreve(self->es, D_RELOGIO_TIMER, INTERVALO_INTERRUPCAO) != ERR_OK) {
    console_printf("SO: problema na programação do timer");
    self->erro_interno = true;
  }

  // define o primeiro quadro livre de memória como o seguinte àquele que
  //   contém o endereço final da memória protegida (que não podem ser usadas
  //   por programas de usuário)
  // t3: o controle de memória livre deve ser mais aprimorado que isso  
  self->quadro_livre = CPU_END_FIM_PROT / TAM_PAGINA + 1;

  /* recomputa quadros livres/ocupados para métricas: */
  int total_quadros = mem_tam(self->mem) / TAM_PAGINA;
  if (total_quadros < 0) total_quadros = 0;
  if (self->quadro_livre < 0) self->quadro_livre = 0;
  if (self->quadro_livre > total_quadros) self->quadro_livre = total_quadros;
  self->total_frames = total_quadros;
  self->frames_allocated = self->quadro_livre; /* initial reserved frames */
  self->frames_free = total_quadros - self->frames_allocated;

  // t2: deveria criar um processo para o init, e inicializar o estado do
  //   processador para esse processo com os registradores zerados, exceto
  //   o PC e o modo.
  // como não tem suporte a processos, está carregando os valores dos
  //   registradores diretamente no estado da CPU mantido pelo SO; daí vai
  //   copiar para o início da memória pelo despachante, de onde a CPU vai
  //   carregar para os seus registradores quando executar a instrução RETI
  //   em bios.asm (que é onde está a instrução CHAMAC que causou a execução
  //   deste código

  // coloca o programa init na memória
  processo_t processo = ALGUM_PROCESSO; // deveria inicializar um processo...
  ender = so_carrega_programa(self, processo, "init.maq");
  if (ender == -1) {
    console_printf("SO: problema na carga do programa inicial");
    self->erro_interno = true;
    return;
  }

  // altera o PC para o endereço de carga e cria o processo init na tabela
  int idx_free = -1;
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) { if (self->processos[i].estado == PROC_MORTO) { idx_free = i; break; } }
  if (idx_free == -1) { console_printf("SO: sem espaço para criar processo init"); self->erro_interno = true; return; }
  proc_t *pr = &self->processos[idx_free];
  pr->pid = self->pid_serial_next++;
  pr->estado = PROC_EXECUTANDO;
  pr->regA = 0; pr->regPC = ender; pr->regX = 0; pr->regERRO = ERR_OK;
  /* cria uma tabela de paginas para o processo init e copia os mapeamentos
     que foram colocados na tabela global durante a carga. Isso garante que
     cargas futuras na tabela global nao afetem a tabela do processo init. */
  pr->tabpag = tabpag_cria();
  if (pr->tabpag != NULL && self->tabpag_global != NULL && ender >= 0) {
    int pagina = ender / TAM_PAGINA;
    while (true) {
      int quadro;
      err_t trad = tabpag_traduz(self->tabpag_global, pagina, &quadro);
      if (trad != ERR_OK) break;
      tabpag_define_quadro(pr->tabpag, pagina, quadro);
      if (self->frame_owner_pid != NULL && quadro >= 0 && quadro < self->total_frames) {
        self->frame_owner_pid[quadro] = pr->pid;
        self->frame_owner_pagina[quadro] = pagina;
        so_enfileira_quadro(self, quadro);
      }
      pagina++;
    }
  }
  pr->waiting_pid = 0; pr->pending_es_op = 0; pr->pending_es_data = 0;
  pr->created_tick = (int)self->tick_count;
  self->idx_corrente = idx_free;
  pr->dev_entrada = D_TERM_A + idx_free * 4 + TERM_TECLADO;
  pr->dev_saida = D_TERM_A + idx_free * 4 + TERM_TELA;
  self->total_proc_criados++;
  console_printf("SO: processo init criado pid=%d idx=%d carga=%d", pr->pid, idx_free, ender);
  self->init_pid = pr->pid;
}

// interrupção gerada quando a CPU identifica um erro
static void so_trata_irq_err_cpu(so_t *self)
{
  // Ocorreu um erro interno na CPU
  // Ler o código de erro do processo corrente (se houver) ou dos regs temporários
  bool handled = false;
  if (self->idx_corrente == -1) {
    err_t err = self->regERRO;
    console_printf("SO: IRQ não tratada -- erro na CPU (sem processo): %s (%d)", err_nome(err), self->regComplemento);
    // sem processo corrente não sabemos tratar; handled permanece false
  } else {
    proc_t *pr = &self->processos[self->idx_corrente];
    err_t err = pr->regERRO;
    console_printf("SO: IRQ não tratada -- erro na CPU: %s (%d)", err_nome(err), pr->regComplemento);
    if (err == ERR_PAG_AUSENTE) {
      self->page_faults++;
      console_printf("SO-DIAG: falha de pagina detectada em complemento=%d (page_faults=%d)", pr->regComplemento, self->page_faults);
      /* tenta tratar page-fault: localizar pagina virtual e carregar na memoria */
      int complemento = pr->regComplemento;
      int pagina = complemento / TAM_PAGINA;
      console_printf("SO: tratando page-fault pid=%d pagina=%d", pr->pid, pagina);
      if (pr->tabpag == NULL) {
        pr->tabpag = tabpag_cria();
      }
      int quadro = so_aloca_quadro(self);
      if (quadro == -1) {
        console_printf("SO: sem quadro disponivel para tratar page-fault");
        handled = false;
      } else {
        /* traz a pagina da memoria secundaria (se existir) */
        if (so_swap_in_pagina(self, pr->pid, pagina, quadro) != ERR_OK) {
          console_printf("SO: aviso - swap-in falhou para pid=%d pagina=%d quadro=%d", pr->pid, pagina, quadro);
          /* mesmo se swap-in falhar, tentamos mapear a pagina (pode ser nova) */
        }
        /* define mapeamento na tabela de paginas do processo */
        tabpag_define_quadro(pr->tabpag, pagina, quadro);
        /* registra dono do quadro e enfileira para politica FIFO */
        self->frame_owner_pid[quadro] = pr->pid;
        self->frame_owner_pagina[quadro] = pagina;
        so_enfileira_quadro(self, quadro);
        handled = true;
      }
    }
    console_printf("SO-DIAG: idx_corrente=%d pid=%d estado=%d", self->idx_corrente, pr->pid, pr->estado);
    console_printf("SO-DIAG: PC salvo=%03d A=%06d X=%06d ERRO=%d complemento=%d", pr->regPC, pr->regA, pr->regX, pr->regERRO, pr->regComplemento);
    // tambem mostre o estado temporario do SO (quando nao ha processo corrente os regs ficam em self->reg*)
    console_printf("SO-DIAG: regs_SO PC=%03d A=%06d X=%06d ERRO=%d complemento=%d", self->regPC, self->regA, self->regX, self->regERRO, self->regComplemento);
    /* Se o erro for instrução inválida, mostrar o conteúdo da memória
       ao redor do PC salvo para entender o que está sendo lido/executado. */
    if (err == ERR_INSTR_INV) {
      int pc = pr->regPC;
      int pagina = pc / TAM_PAGINA;
      int desloc = pc % TAM_PAGINA;
      int quadro;
      if (pr->tabpag != NULL && tabpag_traduz(pr->tabpag, pagina, &quadro) == ERR_OK) {
        int base_fis = quadro * TAM_PAGINA;
        console_printf("SO-DUMP: pid=%d pc=%d pag=%d quadro=%d base_fis=%d", pr->pid, pc, pagina, quadro, base_fis);
        for (int off = -3; off <= 3; off++) {
          int addr = base_fis + desloc + off;
          if (addr < 0 || addr >= mem_tam(self->mem)) { console_printf("  [%+d] addr=%d (fora)", off, addr); continue; }
          int val;
          if (mem_le(self->mem, addr, &val) == ERR_OK) console_printf("  [%+d] addr=%d val=%d", off, addr, val);
          else console_printf("  [%+d] addr=%d (leitura erro)", off, addr);
        }
      } else {
        console_printf("SO-DUMP: pid=%d pc=%d pag=%d -> pagina nao mapeada (nao é possivel examinar memoria)", pr->pid, pc, pagina);
      }
    }
  }
  self->erro_interno = !handled;
}

// interrupção gerada quando o timer expira
static void so_trata_irq_relogio(so_t *self)
{
  // rearma o interruptor do relógio e reinicializa o timer para a próxima interrupção
  err_t e1, e2;
  e1 = es_escreve(self->es, D_RELOGIO_INTERRUPCAO, 0); // desliga o sinalizador de interrupção
  e2 = es_escreve(self->es, D_RELOGIO_TIMER, INTERVALO_INTERRUPCAO);
  if (e1 != ERR_OK || e2 != ERR_OK) {
    console_printf("SO: problema da reinicialização do timer");
    self->erro_interno = true;
  }
  
  // implementar preempção e contadores (portado de T2)
  self->tick_count++;
  self->instr_count += INTERVALO_INTERRUPCAO;
  bool any_active = false;
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
    if (self->processos[i].estado == PROC_PRONTO || self->processos[i].estado == PROC_EXECUTANDO) { any_active = true; break; }
  }
  if (!any_active) self->idle_instr += INTERVALO_INTERRUPCAO;

  if (self->idx_corrente != -1) {
    self->quantum_restante--;
    if (self->quantum_restante <= 0) {
      proc_t *cur = &self->processos[self->idx_corrente];
      if (cur->estado == PROC_EXECUTANDO) {
        int t_exec = (int)(self->tick_count - cur->last_scheduled_tick);
        if (cur->quantum > 0) {
          double frac = (double)t_exec / (double)cur->quantum;
          cur->prio = (cur->prio + frac) / 2.0;
        }
        cur->time_exec += (long long)t_exec * INTERVALO_INTERRUPCAO;
        cur->num_preempcoes++;
        self->total_preempcoes++;
        if (self->scheduler_mode == SCHED_RR) enqueue_proc(self, self->idx_corrente);
        cur->estado = PROC_PRONTO;
        cur->last_state_tick = (int)self->tick_count;
        self->idx_corrente = -1;
      }
    }
  }
}

// foi gerada uma interrupção para a qual o SO não está preparado
static void so_trata_irq_desconhecida(so_t *self, int irq)
{
  console_printf("SO: não sei tratar IRQ %d (%s)", irq, irq_nome(irq));
  self->erro_interno = true;
}


// ---------------------------------------------------------------------
// CHAMADAS DE SISTEMA {{{1
// ---------------------------------------------------------------------

// funções auxiliares para cada chamada de sistema
static void so_chamada_le(so_t *self);
static void so_chamada_escr(so_t *self);
static void so_chamada_cria_proc(so_t *self);
static void so_chamada_mata_proc(so_t *self);
static void so_chamada_espera_proc(so_t *self);

static void so_trata_irq_chamada_sistema(so_t *self)
{
  int caller_idx_local = self->idx_corrente;
  int id_chamada = (caller_idx_local == -1) ? self->regA : self->processos[caller_idx_local].regA;
  if (id_chamada != 0) console_printf("SO: chamada de sistema %d", id_chamada);

  int caller_idx = self->idx_corrente;
  int caller_pid = (caller_idx == -1) ? 0 : self->processos[caller_idx].pid;
  int caller_pc = (caller_idx == -1) ? self->regPC : self->processos[caller_idx].regPC;
  int found = 0;
  for (int i = 0; i < 32; i++) { if (self->diag_buf_pid[i] == caller_pid && self->diag_buf_pc[i] == caller_pc) { found = 1; break; } }
  if (!found) {
    int idx = self->diag_buf_next % 32;
    self->diag_buf_pid[idx] = caller_pid;
    self->diag_buf_pc[idx] = caller_pc;
    self->diag_buf_next = (self->diag_buf_next + 1) % 32;
    console_printf("SO-DIAG: CHAMAS de pid=%d idx=%d PC=%03d A=%d", caller_pid, caller_idx, caller_pc, id_chamada);
  }

  switch (id_chamada) {
    case 0:
      if (self->idx_corrente == -1) self->regA = 0; else self->processos[self->idx_corrente].regA = 0;
      return;
    case SO_LE:
      so_chamada_le(self); break;
    case SO_ESCR:
      so_chamada_escr(self); break;
    case SO_CRIA_PROC:
      so_chamada_cria_proc(self); break;
    case SO_MATA_PROC:
      so_chamada_mata_proc(self); break;
    case SO_ESPERA_PROC:
      so_chamada_espera_proc(self); break;
    default:
      console_printf("SO: chamada de sistema desconhecida (%d)", id_chamada);
      if (self->idx_corrente == -1) self->regA = -1; else self->processos[self->idx_corrente].regA = -1;
  }
}

// implementação da chamada se sistema SO_LE
// faz a leitura de um dado da entrada corrente do processo, coloca o dado no reg A
static void so_chamada_le(so_t *self)
{
  int caller_idx = self->idx_corrente;
  int dev_ok, dev_read;
  if (caller_idx == -1) {
    dev_ok = D_TERM_A_TECLADO_OK;
    dev_read = D_TERM_A_TECLADO;
    for (;;) {
      int estado;
      if (es_le(self->es, dev_ok, &estado) != ERR_OK) { console_printf("SO: problema no acesso ao estado do teclado"); self->erro_interno = true; return; }
      if (estado != 0) break;
      console_tictac(self->console);
    }
    int dado;
    if (es_le(self->es, dev_read, &dado) != ERR_OK) { console_printf("SO: problema no acesso ao teclado"); self->erro_interno = true; return; }
    self->regA = dado;
    return;
  }

  proc_t *pr = &self->processos[caller_idx];
  dev_ok = pr->dev_entrada + (TERM_TECLADO_OK - TERM_TECLADO);
  dev_read = pr->dev_entrada;
  int estado;
  if (es_le(self->es, dev_ok, &estado) != ERR_OK) { console_printf("SO: problema no acesso ao estado do teclado"); self->erro_interno = true; return; }
  if (estado == 0) {
    pr->pending_es_op = 1;
    pr->pending_es_data = 0;
    if (pr->quantum > 0) {
      int t_exec = pr->quantum - self->quantum_restante;
      double frac = (double)t_exec / (double)pr->quantum;
      pr->prio = (pr->prio + frac) / 2.0;
    }
    pr->estado = PROC_BLOQUEADO;
    pr->in_queue = 0;
    self->idx_corrente = -1;
    return;
  }
  int dado;
  if (es_le(self->es, dev_read, &dado) != ERR_OK) { console_printf("SO: problema no acesso ao teclado"); self->erro_interno = true; return; }
  pr->regA = dado;
}

// implementação da chamada se sistema SO_ESCR
// escreve o valor do reg X na saída corrente do processo
static void so_chamada_escr(so_t *self)
{
  int caller_idx = self->idx_corrente;
  if (caller_idx == -1) {
    int dev_ok = D_TERM_A_TELA_OK;
    int dev_write = D_TERM_A_TELA;
    for (;;) {
      int estado;
      if (es_le(self->es, dev_ok, &estado) != ERR_OK) { console_printf("SO: problema no acesso ao estado da tela"); self->erro_interno = true; return; }
      if (estado != 0) break;
      console_tictac(self->console);
    }
    int dado = self->regX;
    if (es_escreve(self->es, dev_write, dado) != ERR_OK) { console_printf("SO: problema no acesso à tela"); self->erro_interno = true; return; }
    self->regA = 0; return;
  }

  proc_t *pr = &self->processos[caller_idx];
  int dev_ok = pr->dev_saida + (TERM_TELA_OK - TERM_TELA);
  int dev_write = pr->dev_saida;
  int estado;
  if (es_le(self->es, dev_ok, &estado) != ERR_OK) { console_printf("SO: problema no acesso ao estado da tela"); self->erro_interno = true; return; }
  if (estado == 0) {
    pr->pending_es_op = 2;
    pr->pending_es_data = pr->regX;
    if (pr->quantum > 0) {
      int t_exec = pr->quantum - self->quantum_restante;
      double frac = (double)t_exec / (double)pr->quantum;
      pr->prio = (pr->prio + frac) / 2.0;
    }
    pr->estado = PROC_BLOQUEADO;
    pr->in_queue = 0;
    self->idx_corrente = -1;
    return;
  }
  int dado = pr->regX;
  if (es_escreve(self->es, dev_write, dado) != ERR_OK) { console_printf("SO: problema no acesso à tela"); self->erro_interno = true; return; }
  pr->regA = 0;
}

// implementação da chamada se sistema SO_CRIA_PROC
// cria um processo
static void so_chamada_cria_proc(so_t *self)
{
  // ainda sem suporte a processos, carrega programa e passa a executar ele
  // quem chamou o sistema não vai mais ser executado, coitado!
  // t2: deveria criar um novo processo
  // t3: identifica direito esses processos
  int caller_idx = self->idx_corrente;
  int ender_proc = (caller_idx == -1) ? self->regX : self->processos[caller_idx].regX;
  char nome[100];
  if (!so_copia_str_do_processo(self, 100, nome, ender_proc, (caller_idx==-1)?NENHUM_PROCESSO:caller_idx)) {
    if (caller_idx == -1) self->regA = -1; else self->processos[caller_idx].regA = -1;
    return;
  }
  int ender_carga = so_carrega_programa(self, ALGUM_PROCESSO, nome);
  if (ender_carga < 0) { if (caller_idx == -1) self->regA = -1; else self->processos[caller_idx].regA = -1; return; }

  int idx_new = -1;
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) { if (self->processos[i].estado == PROC_MORTO) { idx_new = i; break; } }
  if (idx_new == -1) { if (caller_idx == -1) self->regA = -1; else self->processos[caller_idx].regA = -1; return; }

  proc_t *pr = &self->processos[idx_new];
  pr->pid = self->pid_serial_next++;
  pr->regPC = ender_carga;
  pr->regA = 0; pr->regX = 0; pr->regERRO = ERR_OK;
  pr->regComplemento = 0;
  /* cria a tabela de paginas do processo e copia os mapeamentos do
     carregamento feito na tabela global, para que o processo veja o
     código e dados carregados. */
  pr->tabpag = tabpag_cria();
  if (pr->tabpag != NULL && self->tabpag_global != NULL && ender_carga >= 0) {
    int pagina = ender_carga / TAM_PAGINA;
    while (true) {
      int quadro;
      err_t trad = tabpag_traduz(self->tabpag_global, pagina, &quadro);
      if (trad != ERR_OK) break;
      tabpag_define_quadro(pr->tabpag, pagina, quadro);
      if (self->frame_owner_pid != NULL && quadro >= 0 && quadro < self->total_frames) {
        self->frame_owner_pid[quadro] = pr->pid;
        self->frame_owner_pagina[quadro] = pagina;
        so_enfileira_quadro(self, quadro);
      }
      pagina++;
    }
  }
  /* diagnóstico mínimo: lista os primeiros mapeamentos copiados para o processo */
  if (pr->tabpag != NULL) {
    int p0 = ender_carga / TAM_PAGINA;
    for (int pp = p0; pp < p0 + 4; pp++) {
      int q;
      err_t t = tabpag_traduz(pr->tabpag, pp, &q);
      if (t == ERR_OK) console_printf("SO-DIAG-CARGA: proc_idx=%d pid=%d pag=%d -> quadro=%d", idx_new, pr->pid, pp, q);
      else console_printf("SO-DIAG-CARGA: proc_idx=%d pid=%d pag=%d -> (nao mapeada)", idx_new, pr->pid, pp);
    }
  }
  pr->estado = PROC_PRONTO; pr->prio = 0.5; pr->quantum = self->quantum;
  pr->created_tick = (int)self->tick_count;
  enqueue_proc(self, idx_new);
  if (caller_idx == -1) self->regA = pr->pid; else self->processos[caller_idx].regA = pr->pid;
  self->total_proc_criados++;
}

// implementação da chamada se sistema SO_MATA_PROC
// mata o processo com pid X (ou o processo corrente se X é 0)
static void so_chamada_mata_proc(so_t *self)
{
  int caller_idx = self->idx_corrente;
  int pid_x = (caller_idx == -1) ? self->regX : self->processos[caller_idx].regX;
  int target_pid = pid_x;
  if (target_pid == 0) {
      if (caller_idx == -1) { self->regA = -1; return; }
    target_pid = self->processos[caller_idx].pid;
  }
  int idx_found = -1;
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) { if (self->processos[i].pid == target_pid) { idx_found = i; break; } }
  if (idx_found == -1) { if (caller_idx == -1) self->regA = -1; else self->processos[caller_idx].regA = -1; return; }

  proc_t *victim = &self->processos[idx_found];
  if (victim->tabpag != NULL) { tabpag_destroi(victim->tabpag); victim->tabpag = NULL; }
  victim->estado = PROC_MORTO;
  victim->end_tick = (int)self->tick_count;
  if (self->idx_corrente == idx_found) self->idx_corrente = -1;
  for (int j = 0; j < SO_MAX_PROCESSOS; j++) {
    if (self->processos[j].waiting_pid == target_pid) {
      self->processos[j].waiting_pid = 0;
      if (self->processos[j].estado == PROC_BLOQUEADO) {
        self->processos[j].estado = PROC_PRONTO;
        enqueue_proc(self, j);
      }
      self->processos[j].regA = 0;
    }
  }
  if (caller_idx == -1) self->regA = 0; else self->processos[caller_idx].regA = 0;
  if (target_pid == self->init_pid) so_imprime_relatorio(self);
  if (target_pid == self->init_pid) {
    /* encerra a execução: limpa o timer e faz com que o despachante peça
       que a CPU execute PARA (so_despacha retornará 1 porque não haverá
       processo corrente). Isso reproduz o comportamento de término do T2. */
    if (self->es != NULL) {
      es_escreve(self->es, D_RELOGIO_TIMER, 0);
      es_escreve(self->es, D_RELOGIO_INTERRUPCAO, 0);
    }
    self->idx_corrente = -1;
  }
}

// implementação da chamada se sistema SO_ESPERA_PROC
// espera o fim do processo com pid X
static void so_chamada_espera_proc(so_t *self)
{
  int caller_idx = self->idx_corrente;
  int pid_x = (caller_idx == -1) ? self->regX : self->processos[caller_idx].regX;
  if (caller_idx == -1) { if (caller_idx == -1) self->regA = -1; return; }
  if (pid_x == 0) { self->processos[caller_idx].regA = -1; return; }
  int idx_found = -1;
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) { if (self->processos[i].pid == pid_x) { idx_found = i; break; } }
  if (idx_found == -1) { self->processos[caller_idx].regA = -1; return; }
  if (self->processos[idx_found].estado == PROC_MORTO) { self->processos[caller_idx].regA = 0; return; }
  if (idx_found == caller_idx) { self->processos[caller_idx].regA = -1; return; }
  proc_t *caller = &self->processos[caller_idx];
  if (caller->quantum > 0) {
    int t_exec = caller->quantum - self->quantum_restante;
    double frac = (double)t_exec / (double)caller->quantum;
    caller->prio = (caller->prio + frac) / 2.0;
  }
  self->processos[caller_idx].waiting_pid = pid_x;
  self->processos[caller_idx].estado = PROC_BLOQUEADO;
  self->processos[caller_idx].in_queue = 0;
  self->idx_corrente = -1;
}


// ---------------------------------------------------------------------
// CARGA DE PROGRAMA {{{1
// ---------------------------------------------------------------------

// funções auxiliares
static int so_carrega_programa_na_memoria_fisica(so_t *self, programa_t *programa);
static int so_carrega_programa_na_memoria_virtual(so_t *self,
                                                  programa_t *programa,
                                                  processo_t processo);

// carrega o programa na memória
// se processo for NENHUM_PROCESSO, carrega o programa na memória física
//   senão, carrega na memória virtual do processo
// retorna o endereço de carga ou -1
static int so_carrega_programa(so_t *self, processo_t processo,
                               char *nome_do_executavel)
{
  console_printf("SO: carga de '%s'", nome_do_executavel);

  programa_t *programa = prog_cria(nome_do_executavel);
  if (programa == NULL) {
    console_printf("Erro na leitura do programa '%s'\n", nome_do_executavel);
    return -1;
  }

  int end_carga;
  if (processo == NENHUM_PROCESSO) {
    end_carga = so_carrega_programa_na_memoria_fisica(self, programa);
  } else {
    end_carga = so_carrega_programa_na_memoria_virtual(self, programa, processo);
  }

  prog_destroi(programa);
  return end_carga;
}

static int so_carrega_programa_na_memoria_fisica(so_t *self, programa_t *programa)
{
  int end_ini = prog_end_carga(programa);
  int end_fim = end_ini + prog_tamanho(programa);

  for (int end = end_ini; end < end_fim; end++) {
    if (mem_escreve(self->mem, end, prog_dado(programa, end)) != ERR_OK) {
      console_printf("Erro na carga da memória, endereco %d\n", end);
      return -1;
    }
  }

  console_printf("SO: carga na memória física %d-%d", end_ini, end_fim);
  return end_ini;
}

static int so_carrega_programa_na_memoria_virtual(so_t *self,
                                                  programa_t *programa,
                                                  processo_t processo)
{
  // t3: isto tá furado...
  // está simplesmente lendo para o próximo quadro que nunca foi ocupado,
  //   nem testa se tem memória disponível
  // com memória virtual, a forma mais simples de implementar a carga de um
  //   programa é carregá-lo para a memória secundária, e mapear todas as páginas
  //   da tabela de páginas do processo como inválidas. Assim, as páginas serão
  //   colocadas na memória principal por demanda. Para simplificar ainda mais, a
  //   memória secundária pode ser alocada da forma como a principal está sendo
  //   alocada aqui (sem reuso)
  int end_virt_ini = prog_end_carga(programa);
  // o código abaixo só funciona se o programa iniciar no início de uma página
  if ((end_virt_ini % TAM_PAGINA) != 0) return -1;
  int end_virt_fim = end_virt_ini + prog_tamanho(programa) - 1;
  int pagina_ini = end_virt_ini / TAM_PAGINA;
  int pagina_fim = end_virt_fim / TAM_PAGINA;
  int n_paginas = pagina_fim - pagina_ini + 1;
  int quadro_ini = self->quadro_livre;
  int quadro_fim = quadro_ini + n_paginas - 1;
  // mapeia as páginas nos quadros
  for (int i = 0; i < n_paginas; i++) {
    tabpag_define_quadro(self->tabpag_global, pagina_ini + i, quadro_ini + i);
  }
  self->quadro_livre = quadro_fim + 1;

  // carrega o programa na memória principal
  int end_fis_ini = quadro_ini * TAM_PAGINA;
  int end_fis = end_fis_ini;
  for (int end_virt = end_virt_ini; end_virt <= end_virt_fim; end_virt++) {
    if (mem_escreve(self->mem, end_fis, prog_dado(programa, end_virt)) != ERR_OK) {
      console_printf("Erro na carga da memória, end virt %d fís %d\n", end_virt,
                     end_fis);
      return -1;
    }
    end_fis++;
  }
  console_printf("SO: carga na memória virtual V%d-%d F%d-%d npag=%d",
                 end_virt_ini, end_virt_fim, end_fis_ini, end_fis - 1, n_paginas);
  return end_virt_ini;
}

// ---------------------------------------------------------------------
// HELPERS DE SWAP (memoria secundaria) {{{1
// ---------------------------------------------------------------------

// procura um slot livre no swap e retorna seu indice, ou -1 se nenhum
static int so_swap_find_free_slot(so_t *self)
{
  if (self->swap_slots == 0) return -1;
  for (int i = 0; i < self->swap_slots; i++) {
    if (self->swap_owner_pid[i] == 0) return i;
  }
  return -1;
}

// encontra o slot correspondente a (pid,pagina), retorna -1 se nao existir
static int so_swap_find_slot_for(so_t *self, int pid, int pagina)
{
  if (self->swap_slots == 0) return -1;
  for (int i = 0; i < self->swap_slots; i++) {
    if (self->swap_owner_pid[i] == pid && self->swap_owner_pagina[i] == pagina) return i;
  }
  return -1;
}

// copia a pagina virtual 'pagina' do quadro fisico 'quadro' para um slot de swap
// reservado para o processo 'pid'. Retorna ERR_OK em sucesso.
static err_t so_swap_out_pagina(so_t *self, int pid, int pagina, int quadro)
{
  if (self->mem_sec == NULL) return ERR_END_INV;
  int slot = so_swap_find_slot_for(self, pid, pagina);
  if (slot == -1) {
    slot = so_swap_find_free_slot(self);
    if (slot == -1) return ERR_END_INV;
  }
  int base_fis = quadro * TAM_PAGINA;
  int base_sec = slot * TAM_PAGINA;
  int tam_mem = mem_tam(self->mem);
  int tam_sec = mem_tam(self->mem_sec);
  if (base_fis < 0 || base_sec < 0) return ERR_END_INV;
  if (base_fis + TAM_PAGINA > tam_mem) return ERR_END_INV;
  if (base_sec + TAM_PAGINA > tam_sec) return ERR_END_INV;
  for (int off = 0; off < TAM_PAGINA; off++) {
    int valor;
    if (mem_le(self->mem, base_fis + off, &valor) != ERR_OK) return ERR_END_INV;
    if (mem_escreve(self->mem_sec, base_sec + off, valor) != ERR_OK) return ERR_END_INV;
  }
  /* marca o slot como ocupado por (pid,pagina) */
  self->swap_owner_pid[slot] = pid;
  self->swap_owner_pagina[slot] = pagina;
  self->swap_outs++;
  return ERR_OK;
}

// copia a pagina virtual 'pagina' da memoria secundaria (swap) para o quadro fisico
// 'quadro'. Retorna ERR_OK em sucesso.
static err_t so_swap_in_pagina(so_t *self, int pid, int pagina, int quadro)
{
  if (self->mem_sec == NULL) return ERR_END_INV;
  int slot = so_swap_find_slot_for(self, pid, pagina);
  if (slot == -1) return ERR_END_INV;
  int base_fis = quadro * TAM_PAGINA;
  int base_sec = slot * TAM_PAGINA;
  int tam_mem = mem_tam(self->mem);
  int tam_sec = mem_tam(self->mem_sec);
  if (base_fis < 0 || base_sec < 0) return ERR_END_INV;
  if (base_fis + TAM_PAGINA > tam_mem) return ERR_END_INV;
  if (base_sec + TAM_PAGINA > tam_sec) return ERR_END_INV;

  for (int off = 0; off < TAM_PAGINA; off++) {
    int valor;
    if (mem_le(self->mem_sec, base_sec + off, &valor) != ERR_OK) return ERR_END_INV;
    if (mem_escreve(self->mem, base_fis + off, valor) != ERR_OK) return ERR_END_INV;
  }
  /* libera o slot de swap */
  self->swap_owner_pid[slot] = 0;
  self->swap_owner_pagina[slot] = -1;
  self->swap_ins++;
  return ERR_OK;
}

// ---------------------------------------------------------------------
// ALLOCADOR SIMPLES DE QUADROS (provisorio) {{{1
// ---------------------------------------------------------------------

// retorna o indice de um quadro fisico livre, ou -1 se nenhum disponivel
static int so_aloca_quadro(so_t *self)
{
  // se ainda houver quadros nao usados (quadro_livre aponta para o proximo)
  int total_quadros = self->total_frames; /* mem_tam(self->mem) / TAM_PAGINA */
  if (self->quadro_livre < total_quadros) {
    int q = self->quadro_livre;
    self->quadro_livre++;
    self->frames_allocated++;
    if (self->frames_free > 0) self->frames_free--;
    /* quadro novo, ainda sem dono; o dono sera atribuido quando mapeado */
    if (self->frame_owner_pid != NULL) self->frame_owner_pid[q] = 0;
    if (self->frame_owner_pagina != NULL) self->frame_owner_pagina[q] = -1;
    return q;
  }
  // nenhum quadro livre simples disponivel -> selecionar vitima pela FIFO
  // retiramos o quadro mais antigo da fila de quadros ocupados
  int tentativa = 0;
  while (tentativa < total_quadros) {
    if (self->frames_fifo_count == 0) break;
    int q = self->fila_quadros[self->frames_fifo_head];
    // verifica se o quadro ainda e ocupado
    if (q < 0 || q >= total_quadros) { /* inconsistencia: remove e continua */
      self->frames_fifo_head = (self->frames_fifo_head + 1) % total_quadros;
      self->frames_fifo_count--;
      tentativa++;
      continue;
    }
    int owner = (self->frame_owner_pid != NULL) ? self->frame_owner_pid[q] : 0;
    int owner_pag = (self->frame_owner_pagina != NULL) ? self->frame_owner_pagina[q] : -1;
    // desenfileira este quadro (sera devolvido para uso)
    self->frames_fifo_head = (self->frames_fifo_head + 1) % total_quadros;
    self->frames_fifo_count--;
    // se estiver livre (owner==0), pular e tentar outro
    if (owner == 0) { tentativa++; continue; }
    // econtramos um vitima ocupado
    // faz swap-out do conteudo do quadro para memoria secundaria
    if (owner_pag >= 0) {
      so_swap_out_pagina(self, owner, owner_pag, q);
    }
    // invalida a pagina do processo dono
    if (owner != 0) {
      int idx_found = -1;
      for (int i = 0; i < SO_MAX_PROCESSOS; i++) { if (self->processos[i].pid == owner) { idx_found = i; break; } }
      if (idx_found != -1 && self->processos[idx_found].tabpag != NULL) {
        tabpag_invalida_pagina(self->processos[idx_found].tabpag, owner_pag);
      }
    }
    /* agora o quadro esta livre para ser reutilizado */
    if (self->frame_owner_pid != NULL) self->frame_owner_pid[q] = 0;
    if (self->frame_owner_pagina != NULL) self->frame_owner_pagina[q] = -1;
    return q;
  }
  return -1;
}

// enfileira um quadro na fila FIFO de substituicao
static void so_enfileira_quadro(so_t *self, int quadro)
{
  if (quadro < 0 || quadro >= self->total_frames) return;
  if (self->frames_fifo_count >= self->total_frames) return; /* cheio */
  self->fila_quadros[self->frames_fifo_tail] = quadro;
  self->frames_fifo_tail = (self->frames_fifo_tail + 1) % self->total_frames;
  self->frames_fifo_count++;
}


// ---------------------------------------------------------------------
// ACESSO À MEMÓRIA DOS PROCESSOS {{{1
// ---------------------------------------------------------------------

// copia uma string da memória do processo para o vetor str.
// retorna false se erro (string maior que vetor, valor não char na memória,
//   erro de acesso à memória)
// O endereço é um endereço virtual de um processo.
// t3: Com memória virtual, cada valor do espaço de endereçamento do processo
//   pode estar em memória principal ou secundária (e tem que achar onde)
static bool so_copia_str_do_processo(so_t *self, int tam, char str[tam],
                                     int end_virt, processo_t processo)
{
  if (processo == NENHUM_PROCESSO) return false;
  for (int indice_str = 0; indice_str < tam; indice_str++) {
    int caractere;
    // não tem memória virtual implementada, posso usar a mmu para traduzir
    //   os endereços e acessar a memória, porque todo o conteúdo do processo
    //   está na memória principal, e só temos uma tabela de páginas
    if (mmu_le(self->mmu, end_virt + indice_str, &caractere, usuario) != ERR_OK) {
      return false;
    }
    if (caractere < 0 || caractere > 255) {
      return false;
    }
    str[indice_str] = caractere;
    if (caractere == 0) {
      return true;
    }
  }
  // estourou o tamanho de str
  return false;
}

// vim: foldmethod=marker
