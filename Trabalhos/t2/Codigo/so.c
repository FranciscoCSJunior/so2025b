// so.c
// sistema operacional
// simulador de computador
// so25b

// ---------------------------------------------------------------------
// INCLUDES {{{1
// ---------------------------------------------------------------------

#include "so.h"
#include "dispositivos.h"
#include "err.h"
#include "irq.h"
#include "memoria.h"
#include "programa.h"

#include <stdlib.h>
#include <stdbool.h>


// ---------------------------------------------------------------------
// CONSTANTES E TIPOS {{{1
// ---------------------------------------------------------------------

// intervalo entre interrupções do relógio
#define INTERVALO_INTERRUPCAO 50   // em instruções executadas

struct so_t {
  cpu_t *cpu;
  mem_t *mem;
  es_t *es;
  console_t *console;
  bool erro_interno;
  int verbose; /* controla prints de debug (0=quiet, 1=verbose) */

  int regA, regX, regPC, regERRO; // cópia do estado da CPU
  // t2: tabela de processos, processo corrente, pendências, etc
  // tabela de processos
  proc_t processos[SO_MAX_PROCESSOS];
  // próximo número serial para atribuir ao pid (não reutilizado)
  int pid_serial_next;
  // índice na tabela do processo atualmente em execução (-1 se nenhum)
  int idx_corrente;
  // fila circular de índices de processos prontos (round-robin)
  int fila[SO_MAX_PROCESSOS];
  int fila_head;
  int fila_tail;
  int fila_count;
  // quantum (em número de interrupções de relógio) e contador restante
  int quantum;
  int quantum_restante;
  int scheduler_mode; // SCHED_RR or SCHED_PRIO
  /* métricas do sistema */
  int total_proc_criados;
  long long tick_count; /* número de ticks de relógio desde o início */
  long long instr_count; /* instruções medidas = tick_count * INTERVALO_INTERRUPCAO */
  long long idle_instr; /* instruções em que o sistema ficou ocioso */
  int interrupts_count[64]; /* contador por tipo de IRQ (indexado por irq) */
  int total_preempcoes;
  int init_pid; /* pid do processo init (para detectar fim) */
  /* buffer simples para diagnóstico: registra (pid,pc) já reportados
     para evitar spam ao mostrar qual processo faz chamadas de sistema */
  int diag_buf_pid[32];
  int diag_buf_pc[32];
  int diag_buf_next;
};


// função de tratamento de interrupção (entrada no SO)
static int so_trata_interrupcao(void *argC, int reg_A);

// funções auxiliares
// carrega o programa contido no arquivo na memória do processador; retorna end. inicial
static int so_carrega_programa(so_t *self, char *nome_do_executavel);
// copia para str da memória do processador, até copiar um 0 (retorna true) ou tam bytes
static bool copia_str_da_mem(int tam, char str[tam], mem_t *mem, int ender);


// ---------------------------------------------------------------------
// CRIAÇÃO {{{1
// ---------------------------------------------------------------------

so_t *so_cria(cpu_t *cpu, mem_t *mem, es_t *es, console_t *console)
{
  so_t *self = malloc(sizeof(*self));
  if (self == NULL) return NULL;

  self->cpu = cpu;
  self->mem = mem;
  self->es = es;
  self->console = console;
  self->erro_interno = false;
  /* controla verbosidade via variável de ambiente SO_VERBOSE (1 ativa) */
  {
    char *v = getenv("SO_VERBOSE");
    self->verbose = (v != NULL && v[0] == '1') ? 1 : 0;
  }

  /* inicializa a tabela de processos */
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
    self->processos[i].pid = 0;
    self->processos[i].estado = PROC_MORTO;
    self->processos[i].regA = 0;
    self->processos[i].regPC = 0;
    self->processos[i].regX = 0;
    self->processos[i].regERRO = ERR_OK;
    self->processos[i].dev_entrada = D_TERM_A_TECLADO; // default, será ajustado ao criar processo
    self->processos[i].dev_saida = D_TERM_A_TELA;
    self->processos[i].waiting_pid = 0;
    self->processos[i].pending_es_op = 0;
    self->processos[i].pending_es_data = 0;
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
  self->pid_serial_next = 1; // pid começa em 1
  self->idx_corrente = -1;   // nenhum processo em execução inicialmente
  // inicializa fila de prontos
  self->fila_head = 0;
  self->fila_tail = 0;
  self->fila_count = 0;
  // quantum default (em número de interrupções do relógio)
  self->quantum = 2; // ajuste conforme necessário
  self->quantum_restante = self->quantum;
  self->scheduler_mode = SCHED_RR;
  self->total_proc_criados = 0;
  self->tick_count = 0;
  self->instr_count = 0;
  self->idle_instr = 0;
  for (int i = 0; i < 64; i++) self->interrupts_count[i] = 0;
  self->total_preempcoes = 0;
  self->init_pid = 0;
  /* inicializa buffer de diagnóstico */
  for (int i = 0; i < 32; i++) { self->diag_buf_pid[i] = -1; self->diag_buf_pc[i] = -1; }
  self->diag_buf_next = 0;
  

  // quando a CPU executar uma instrução CHAMAC, deve chamar a função
  //   so_trata_interrupcao, com primeiro argumento um ptr para o SO
  cpu_define_chamaC(self->cpu, so_trata_interrupcao, self);
  return self;
}

void so_set_scheduler_mode(so_t *self, int mode)
{
  if (mode == SCHED_RR || mode == SCHED_PRIO) self->scheduler_mode = mode;
}

void so_destroi(so_t *self)
{
  cpu_define_chamaC(self->cpu, NULL, NULL);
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
static void enqueue_proc(so_t *self, int idx);
static int dequeue_proc(so_t *self);
static void so_imprime_relatorio(so_t *self);

// implementação do relatório final de métricas (top-level)
static void so_imprime_relatorio(so_t *self)
{
  console_printf("SO: ===== RELATÓRIO FINAL =====");
  console_printf("SO: ticks=%lld instr=%lld idle_instr=%lld", self->tick_count, self->instr_count, self->idle_instr);
  console_printf("SO: total_proc_criados=%d total_preempcoes=%d", self->total_proc_criados, self->total_preempcoes);
  // interrupções por tipo (imprime apenas as não-zero)
  for (int irq = 0; irq < 64; irq++) {
    if (self->interrupts_count[irq] != 0) {
      console_printf("SO: irq %d => %d", irq, self->interrupts_count[irq]);
    }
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
  if (irq >= 0 && irq < 64) self->interrupts_count[irq]++;
  // esse print polui bastante, recomendo tirar quando estiver com mais confiança
  if (self->verbose) console_printf("SO: recebi IRQ %d (%s)", irq, irq_nome(irq));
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
      || mem_le(self->mem, 59, &pr->regX) != ERR_OK) {
    console_printf("SO: erro na leitura dos registradores para o processo");
    self->erro_interno = true;
  }
}

static void so_trata_pendencias(so_t *self)
{
  // realiza ações que não são diretamente ligadas com a interrupção que
  // está sendo atendida:
  // - E/S pendente: verifica dispositivos e realiza operações pendentes
  // - desbloqueio de processos esperando outros pids
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
    proc_t *pr = &self->processos[i];
    if (pr->pending_es_op == 0) continue;

    if (pr->pending_es_op == 1) {
      // leitura pendente
      int dev_ok = pr->dev_entrada + (TERM_TECLADO_OK - TERM_TECLADO);
      int estado;
      if (es_le(self->es, dev_ok, &estado) != ERR_OK) {
        console_printf("SO: problema no acesso ao estado do dispositivo (pendente LE)");
        self->erro_interno = true;
        continue;
      }
      if (estado == 0) continue; // ainda não pronto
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
        // contabiliza tempo em bloqueado
        int delta = (int)(self->tick_count - pr->last_state_tick);
        if (delta > 0) pr->time_bloqueado += (long long)delta * INTERVALO_INTERRUPCAO;
        pr->estado = PROC_PRONTO;
        pr->entries_pronto++;
        pr->last_state_tick = (int)self->tick_count;
        // registra tempo de resposta: tempo entre desbloquear e ser escalonado
        pr->last_unblock_tick = (int)self->tick_count;
        enqueue_proc(self, i);
      }
    } else if (pr->pending_es_op == 2) {
      // escrita pendente
      int dev_ok = pr->dev_saida + (TERM_TELA_OK - TERM_TELA);
      int estado;
      if (es_le(self->es, dev_ok, &estado) != ERR_OK) {
        console_printf("SO: problema no acesso ao estado do dispositivo (pendente ESCR)");
        self->erro_interno = true;
        continue;
      }
      if (estado == 0) continue; // ainda não pronto
      int dado = pr->pending_es_data; // valor salvo no momento do bloqueio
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
  // (será tratado ao matar um processo, mas também checamos aqui por segurança)
  // nada a fazer aqui adicionalmente
}

static void so_escalona(so_t *self)
{
  // Escolhe o próximo processo a executar e atualiza `idx_corrente`.
  // Regras simples (conforme README):
  // - se existe um processo atualmente em execução e seu estado é
  //   PROC_EXECUTANDO, mantém esse processo como corrente;
  // - caso contrário, escolhe o primeiro índice na tabela cujo estado
  //   seja PROC_PRONTO, marca-o como PROC_EXECUTANDO e passa a ser
  //   o processo corrente (`idx_corrente`);
  // - se não houver processo pronto, define `idx_corrente = -1`.

  // se já existe um processo em execução e ele continua executando,
  // não faz nada
  if (self->idx_corrente != -1) {
    proc_t *cur = &self->processos[self->idx_corrente];
    if (cur->estado == PROC_EXECUTANDO) {
      return; // mantém o processo corrente
    }
  }

  int novo_idx = -1;
  if (self->scheduler_mode == SCHED_RR) {
    // usa fila round-robin: pega o primeiro da fila de prontos
    novo_idx = dequeue_proc(self);
    if (novo_idx == -1) {
      self->idx_corrente = -1;
      return;
    }
  } else {
    // scheduler por prioridade: escolhe o processo PRONTO com menor valor de prio
    double best_prio = 1e9;
    for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
      if (self->processos[i].estado == PROC_PRONTO) {
        double p = self->processos[i].prio;
        if (p < best_prio) { best_prio = p; novo_idx = i; }
      }
    }
    if (novo_idx == -1) {
      self->idx_corrente = -1;
      return;
    }
  }

  // escolhe o novo processo
  self->processos[novo_idx].estado = PROC_EXECUTANDO;
  // atualiza métricas de transição de estado: tempo no estado PRONTO
  proc_t *pr = &self->processos[novo_idx];
  // contabiliza tempo em PRONTO desde last_state_tick
  if (pr->last_state_tick > 0) {
    int delta = (int)(self->tick_count - pr->last_state_tick);
    if (delta > 0) pr->time_pronto += (long long)delta * INTERVALO_INTERRUPCAO;
  }
  pr->entries_exec++;
  pr->last_scheduled_tick = (int)self->tick_count;
  pr->last_state_tick = (int)self->tick_count;
  self->idx_corrente = novo_idx;
  // reinicia o contador de quantum com o quantum do processo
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
    // sem processo corrente: indica ao tratador que deve suspender a CPU
    // (retorna 1). Não restaura registradores para um processo inexistente.
    return 1;
  } else {
    proc_t *pr = &self->processos[self->idx_corrente];
    if (mem_escreve(self->mem, CPU_END_A, pr->regA) != ERR_OK
        || mem_escreve(self->mem, CPU_END_PC, pr->regPC) != ERR_OK
        || mem_escreve(self->mem, CPU_END_erro, pr->regERRO) != ERR_OK
        || mem_escreve(self->mem, 59, pr->regX) != ERR_OK) {
      console_printf("SO: erro na escrita dos registradores do processo");
      self->erro_interno = true;
    }
  }
  if (self->erro_interno) return 1;
  return 0;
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
  int ender = so_carrega_programa(self, "trata_int.maq");
  if (ender != CPU_END_TRATADOR) {
    console_printf("SO: problema na carga do programa de tratamento de interrupção");
    self->erro_interno = true;
  }

  // programa o relógio para gerar uma interrupção após INTERVALO_INTERRUPCAO
  if (es_escreve(self->es, D_RELOGIO_TIMER, INTERVALO_INTERRUPCAO) != ERR_OK) {
    console_printf("SO: problema na programação do timer");
    self->erro_interno = true;
  }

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
  ender = so_carrega_programa(self, "init.maq");
  if (ender != 100) {
    console_printf("SO: problema na carga do programa inicial");
    self->erro_interno = true;
    return;
  }

  // altera o PC para o endereço de carga
  self->regPC = ender; // deveria ser no processo

  /* cria a entrada do processo 'init' na tabela de processos */
  int idx_free = -1;
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
    if (self->processos[i].estado == PROC_MORTO) { idx_free = i; break; }
  }
  if (idx_free == -1) {
    console_printf("SO: sem espaço para criar processo init");
    self->erro_interno = true;
    return;
  }
  proc_t *pr = &self->processos[idx_free];
  pr->pid = self->pid_serial_next++;
  pr->estado = PROC_EXECUTANDO;
  pr->regA = 0;
  pr->regPC = ender;
  pr->regX = 0;
  pr->regERRO = ERR_OK;
  pr->waiting_pid = 0;
  pr->pending_es_op = 0;
  pr->pending_es_data = 0;
  /* marca este processo como o corrente */
  self->idx_corrente = idx_free;
  pr->created_tick = (int)self->tick_count;
  self->total_proc_criados++;
  /* mapeia dispositivos de I/O por índice (terminal A,B,C,..) */
  pr->dev_entrada = D_TERM_A + idx_free * 4 + TERM_TECLADO;
  pr->dev_saida = D_TERM_A + idx_free * 4 + TERM_TELA;
  console_printf("SO: processo init criado pid=%d idx=%d carga=%d", pr->pid, idx_free, ender);
  // registra pid do processo init para detectar término
  self->init_pid = pr->pid;
}

// interrupção gerada quando a CPU identifica um erro
static void so_trata_irq_err_cpu(so_t *self)
{
  // Ocorreu um erro interno na CPU
  // O erro está codificado em CPU_END_erro
  // Em geral, causa a morte do processo que causou o erro
  // Ainda não temos processos, causa a parada da CPU
  // t2: com suporte a processos, deveria pegar o valor do registrador erro
  //   no descritor do processo corrente, e reagir de acordo com esse erro
  //   (em geral, matando o processo)
  err_t err = self->regERRO;
  console_printf("SO: IRQ não tratada -- erro na CPU: %s", err_nome(err));
  self->erro_interno = true;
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
  // incrementa o contador de ticks e instruções
  self->tick_count++;
  self->instr_count += INTERVALO_INTERRUPCAO;
  // se não há processos prontos/executando, conta tempo ocioso
  bool any_active = false;
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
    if (self->processos[i].estado == PROC_PRONTO || self->processos[i].estado == PROC_EXECUTANDO) { any_active = true; break; }
  }
  if (!any_active) self->idle_instr += INTERVALO_INTERRUPCAO;

  // trata preempção por quantum (round-robin ou prioridade)
  if (self->idx_corrente != -1) {
    self->quantum_restante--;
    if (self->quantum_restante <= 0) {
      proc_t *cur = &self->processos[self->idx_corrente];
      if (cur->estado == PROC_EXECUTANDO) {
        // calcula t_exec (em ticks) desde que foi escalonado
        int t_exec = (int)(self->tick_count - cur->last_scheduled_tick);
        if (cur->quantum > 0) {
          double frac = (double)t_exec / (double)cur->quantum;
          cur->prio = (cur->prio + frac) / 2.0;
        }
        // atualiza tempo de execução acumulado (em instruções)
        cur->time_exec += (long long)t_exec * INTERVALO_INTERRUPCAO;
        // preempção conta como perda de processador
        cur->num_preempcoes++;
        self->total_preempcoes++;
        if (self->verbose) console_printf("SO: quantum esgotado para pid=%d, preempção (t_exec=%d prio=%.3f)", cur->pid, t_exec, cur->prio);
        if (self->scheduler_mode == SCHED_RR) {
          enqueue_proc(self, self->idx_corrente);
        }
        cur->estado = PROC_PRONTO;
        // atualizar last_state_tick: fechar período de execução
        cur->last_state_tick = (int)self->tick_count;
        self->idx_corrente = -1; // força escalonamento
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

// helper: aloca uma entrada livre na tabela de processos
// retorna índice da tabela alocada ou -1 se não houver espaço
static int so_aloca_processo(so_t *self)
{
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
    if (self->processos[i].estado == PROC_MORTO) {
      proc_t *pr = &self->processos[i];
      pr->pid = self->pid_serial_next++;
      pr->estado = PROC_PRONTO;
      pr->regA = 0;
      pr->regPC = 0;
      pr->regX = 0;
      pr->regERRO = ERR_OK;
      pr->dev_entrada = D_TERM_A + i * 4 + TERM_TECLADO;
      pr->dev_saida = D_TERM_A + i * 4 + TERM_TELA;
      pr->waiting_pid = 0;
      pr->pending_es_op = 0;
      pr->pending_es_data = 0;
      pr->in_queue = 0;
      pr->prio = 0.5;
      pr->quantum = self->quantum;
      pr->created_tick = (int)self->tick_count;
      self->total_proc_criados++;
      return i;
    }
  }
  return -1;
}

// fila helpers
static void enqueue_proc(so_t *self, int idx)
{
  if (idx < 0 || idx >= SO_MAX_PROCESSOS) return;
  proc_t *pr = &self->processos[idx];
  if (pr->in_queue) return; // já enfileirado
  if (self->fila_count >= SO_MAX_PROCESSOS) {
    console_printf("SO: fila cheia, não é possível enfileirar processo %d", pr->pid);
    return;
  }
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
    // marca que não está mais na fila
    self->processos[idx].in_queue = 0;
    // só retorna se o processo ainda estiver pronto
    if (self->processos[idx].estado == PROC_PRONTO) return idx;
    // caso contrário, ignora (pode ter sido morto ou bloqueado)
  }
  return -1;
}

static void so_trata_irq_chamada_sistema(so_t *self)
{
  // a identificação da chamada está no registrador A. Quando há um processo
  // corrente, o registrador A foi salvo no descritor desse processo; caso
  // contrário, foi salvo em self->regA. Usar o valor correto evita ver A==0
  // quando o processo realmente colocou um valor em A antes de executar CHAMAS.
  int caller_idx_local = self->idx_corrente;
  int id_chamada = (caller_idx_local == -1) ? self->regA : self->processos[caller_idx_local].regA;
  /* Evita spam quando a chamada é 0 (comum em alguns programas): imprime
     a mensagem apenas se o SO estiver em modo verbose ou se a chamada
     não for 0. */
  if (self->verbose || id_chamada != 0) {
    console_printf("SO: chamada de sistema %d", id_chamada);
  }

  /* Diagnóstico leve: reporta (apenas uma vez) qual processo/PC chamou o
     sistema para ajudar a identificar loops. Não reporta repetidas vezes;
     guarda (pid,pc) em buffer circular de tamanho 32. */
  int caller_idx = self->idx_corrente;
  int caller_pid = (caller_idx == -1) ? 0 : self->processos[caller_idx].pid;
  int caller_pc = (caller_idx == -1) ? self->regPC : self->processos[caller_idx].regPC;
  int found = 0;
  for (int i = 0; i < 32; i++) {
    if (self->diag_buf_pid[i] == caller_pid && self->diag_buf_pc[i] == caller_pc) { found = 1; break; }
  }
  if (!found) {
    // adiciona no buffer e imprime diagnóstico compacto
    int idx = self->diag_buf_next % 32;
    self->diag_buf_pid[idx] = caller_pid;
    self->diag_buf_pc[idx] = caller_pc;
    self->diag_buf_next = (self->diag_buf_next + 1) % 32;
    console_printf("SO-DIAG: CHAMAS de pid=%d idx=%d PC=%03d A=%d", caller_pid, caller_idx, caller_pc, id_chamada);
  }
  switch (id_chamada) {
    case 0:
      // syscall 0 não definida: tratar como NOP retornando 0 para o chamador
      if (self->idx_corrente == -1) {
        self->regA = 0;
      } else {
        self->processos[self->idx_corrente].regA = 0;
      }
      return;
    case SO_LE:
      so_chamada_le(self);
      break;
    case SO_ESCR:
      so_chamada_escr(self);
      break;
    case SO_CRIA_PROC:
      so_chamada_cria_proc(self);
      break;
    case SO_MATA_PROC:
      so_chamada_mata_proc(self);
      break;
    case SO_ESPERA_PROC:
      so_chamada_espera_proc(self);
      break;
    default:
      console_printf("SO: chamada de sistema desconhecida (%d)", id_chamada);
      // Em vez de tratar como erro interno que para a CPU, retornamos
      // código de erro (-1) no registrador A do chamador e deixamos o
      // sistema continuar. Isso evita que uma syscall não implementada
      // congele a simulação quando o usuário digita comandos do UI.
      if (self->idx_corrente == -1) {
        self->regA = -1;
      } else {
        self->processos[self->idx_corrente].regA = -1;
      }
  }
}

// implementação da chamada se sistema SO_LE
// faz a leitura de um dado da entrada corrente do processo, coloca o dado no reg A
static void so_chamada_le(so_t *self)
{
  // bloqueante: se não houver processo chamador (modo SO), mantém espera ocupada
  int caller_idx = self->idx_corrente;
  int dev_ok, dev_read;
  if (caller_idx == -1) {
    dev_ok = D_TERM_A_TECLADO_OK;
    dev_read = D_TERM_A_TECLADO;
    // sem processo: mantém comportamento de espera ocupada
    for (;;) {
      int estado;
      if (es_le(self->es, dev_ok, &estado) != ERR_OK) {
        console_printf("SO: problema no acesso ao estado do teclado");
        self->erro_interno = true;
        return;
      }
      if (estado != 0) break;
      console_tictac(self->console);
    }
    int dado;
    if (es_le(self->es, dev_read, &dado) != ERR_OK) {
      console_printf("SO: problema no acesso ao teclado");
      self->erro_interno = true;
      return;
    }
    self->regA = dado;
    return;
  }

  // com processo chamador: verifica disponibilidade e, se não pronto, bloqueia
  proc_t *pr = &self->processos[caller_idx];
  dev_ok = pr->dev_entrada + (TERM_TECLADO_OK - TERM_TECLADO);
  dev_read = pr->dev_entrada;
  int estado;
  if (es_le(self->es, dev_ok, &estado) != ERR_OK) {
    console_printf("SO: problema no acesso ao estado do teclado");
    self->erro_interno = true;
    return;
  }
  if (estado == 0) {
    // bloqueia o processo e registra leitura pendente
    pr->pending_es_op = 1; // LE pendente
    pr->pending_es_data = 0;
    // antes de bloquear, atualiza prioridade com o tempo executado
    if (pr->quantum > 0) {
      int t_exec = pr->quantum - self->quantum_restante;
      double frac = (double)t_exec / (double)pr->quantum;
      pr->prio = (pr->prio + frac) / 2.0;
    }
    pr->estado = PROC_BLOQUEADO;
    // não está na fila enquanto bloqueado
    pr->in_queue = 0;
    self->idx_corrente = -1; // força escalonamento
    return;
  }

  // dispositivo pronto: faz a leitura imediatamente
  int dado;
  if (es_le(self->es, dev_read, &dado) != ERR_OK) {
    console_printf("SO: problema no acesso ao teclado");
    self->erro_interno = true;
    return;
  }
  pr->regA = dado;
}

// implementação da chamada se sistema SO_ESCR
// escreve o valor do reg X na saída corrente do processo
static void so_chamada_escr(so_t *self)
{
  // bloqueante: se não houver processo chamador (modo SO), mantém espera ocupada
  int caller_idx = self->idx_corrente;
  if (caller_idx == -1) {
    int dev_ok = D_TERM_A_TELA_OK;
    int dev_write = D_TERM_A_TELA;
    for (;;) {
      int estado;
      if (es_le(self->es, dev_ok, &estado) != ERR_OK) {
        console_printf("SO: problema no acesso ao estado da tela");
        self->erro_interno = true;
        return;
      }
      if (estado != 0) break;
      console_tictac(self->console);
    }
    int dado = self->regX;
    if (es_escreve(self->es, dev_write, dado) != ERR_OK) {
      console_printf("SO: problema no acesso à tela");
      self->erro_interno = true;
      return;
    }
    self->regA = 0;
    return;
  }

  // com processo chamador: verifica disponibilidade e, se não pronto, bloqueia
  proc_t *pr = &self->processos[caller_idx];
  int dev_ok = pr->dev_saida + (TERM_TELA_OK - TERM_TELA);
  int dev_write = pr->dev_saida;
  int estado;
  if (es_le(self->es, dev_ok, &estado) != ERR_OK) {
    console_printf("SO: problema no acesso ao estado da tela");
    self->erro_interno = true;
    return;
  }
  if (estado == 0) {
    // bloqueia o processo e registra escrita pendente
    pr->pending_es_op = 2; // ESCR pendente
    pr->pending_es_data = pr->regX; // salva o dado a escrever
    // antes de bloquear, atualiza prioridade com o tempo executado
    if (pr->quantum > 0) {
      int t_exec = pr->quantum - self->quantum_restante;
      double frac = (double)t_exec / (double)pr->quantum;
      pr->prio = (pr->prio + frac) / 2.0;
    }
    pr->estado = PROC_BLOQUEADO;
    pr->in_queue = 0;
    self->idx_corrente = -1; // força escalonamento
    return;
  }

  // dispositivo pronto: faz a escrita imediatamente
  int dado = pr->regX;
  if (es_escreve(self->es, dev_write, dado) != ERR_OK) {
    console_printf("SO: problema no acesso à tela");
    self->erro_interno = true;
    return;
  }
  pr->regA = 0;
}

// implementação da chamada se sistema SO_CRIA_PROC
// cria um processo
static void so_chamada_cria_proc(so_t *self)
{
  // ainda sem suporte a processos, carrega programa e passa a executar ele
  // quem chamou o sistema não vai mais ser executado, coitado!
  // t2: deveria criar um novo processo

  // em X está o endereço onde está o nome do arquivo (na memória do processo
  // que fez a chamada). obtém X a partir do descritor do processo chamador,
  // se houver um processo corrente, senão usa o campo temporário do SO.
  int caller_idx = self->idx_corrente;
  int ender_proc = (caller_idx == -1) ? self->regX : self->processos[caller_idx].regX;
  char nome[100];
  if (!copia_str_da_mem(100, nome, self->mem, ender_proc)) {
    // erro na leitura do nome
    if (caller_idx == -1) self->regA = -1; else self->processos[caller_idx].regA = -1;
    return;
  }

  int ender_carga = so_carrega_programa(self, nome);
  if (ender_carga < 0) {
    if (caller_idx == -1) self->regA = -1; else self->processos[caller_idx].regA = -1;
    return;
  }

  // aloca uma entrada na tabela de processos
  int idx_new = so_aloca_processo(self);
  if (idx_new == -1) {
    // sem espaço
    if (caller_idx == -1) self->regA = -1; else self->processos[caller_idx].regA = -1;
    return;
  }

  // inicializa o descritor do processo criado
  proc_t *pr = &self->processos[idx_new];
  pr->regPC = ender_carga;
  pr->regA = 0;
  pr->regX = 0;
  pr->regERRO = ERR_OK;
  pr->estado = PROC_PRONTO;
  pr->prio = 0.5;
  pr->quantum = self->quantum;

  pr->prio = 0.5;
  pr->quantum = self->quantum;
  // coloca o processo na fila de prontos
  enqueue_proc(self, idx_new);

  // retorna o pid do processo criado no reg A do chamador
  if (caller_idx == -1) self->regA = pr->pid; else self->processos[caller_idx].regA = pr->pid;
}

// implementação da chamada se sistema SO_MATA_PROC
// mata o processo com pid X (ou o processo corrente se X é 0)
static void so_chamada_mata_proc(so_t *self)
{
  // mata o processo com pid X (ou o processo corrente se X == 0)
  int caller_idx = self->idx_corrente;
  int pid_x = (caller_idx == -1) ? self->regX : self->processos[caller_idx].regX;
  int target_pid = pid_x;
  if (target_pid == 0) {
    if (caller_idx == -1) {
      // não há processo corrente para matar
      self->regA = -1;
      return;
    }
    target_pid = self->processos[caller_idx].pid;
  }

  int idx_found = -1;
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
    if (self->processos[i].pid == target_pid) { idx_found = i; break; }
  }
  if (idx_found == -1) {
    // pid não encontrado
    if (caller_idx == -1) self->regA = -1; else self->processos[caller_idx].regA = -1;
    return;
  }

  // marca o processo como morto
  self->processos[idx_found].estado = PROC_MORTO;
  // registra tempo de término
  self->processos[idx_found].end_tick = (int)self->tick_count;

  // se for o processo corrente, libera o processador
  if (self->idx_corrente == idx_found) {
    self->idx_corrente = -1;
  }

  // acorda processos que estavam esperando por este pid
  for (int j = 0; j < SO_MAX_PROCESSOS; j++) {
    if (self->processos[j].waiting_pid == target_pid) {
      self->processos[j].waiting_pid = 0;
      if (self->processos[j].estado == PROC_BLOQUEADO) {
        self->processos[j].estado = PROC_PRONTO;
        enqueue_proc(self, j);
      }
      self->processos[j].regA = 0; // retorno OK
    }
  }

  // retorno 0 (sucesso) no reg A do chamador
  if (caller_idx == -1) self->regA = 0; else self->processos[caller_idx].regA = 0;

  // se o processo morto era o init, imprime relatório final
  if (target_pid == self->init_pid) {
    so_imprime_relatorio(self);
  }
}

// implementação da chamada se sistema SO_ESPERA_PROC
// espera o fim do processo com pid X
static void so_chamada_espera_proc(so_t *self)
{
  int caller_idx = self->idx_corrente;
  int pid_x = (caller_idx == -1) ? self->regX : self->processos[caller_idx].regX;
  if (caller_idx == -1) {
    // sem processo chamador, não faz sentido bloquear
    self->regA = -1;
    return;
  }

  if (pid_x == 0) {
    // esperar por si mesmo não faz sentido
    self->processos[caller_idx].regA = -1;
    return;
  }

  // procura o pid
  int idx_found = -1;
  for (int i = 0; i < SO_MAX_PROCESSOS; i++) {
    if (self->processos[i].pid == pid_x) { idx_found = i; break; }
  }
  if (idx_found == -1) {
    // pid não existe
    self->processos[caller_idx].regA = -1;
    return;
  }

  // se já estiver morto, retorna OK
  if (self->processos[idx_found].estado == PROC_MORTO) {
    self->processos[caller_idx].regA = 0;
    return;
  }

  // não pode esperar por si mesmo
  if (idx_found == caller_idx) {
    self->processos[caller_idx].regA = -1;
    return;
  }

  // bloqueia o chamador até que o processo alvo termine
  // antes de bloquear, atualiza prioridade do chamador com o tempo executado
  proc_t *caller = &self->processos[caller_idx];
  if (caller->quantum > 0) {
    int t_exec = caller->quantum - self->quantum_restante;
    double frac = (double)t_exec / (double)caller->quantum;
    caller->prio = (caller->prio + frac) / 2.0;
  }
  self->processos[caller_idx].waiting_pid = pid_x;
  self->processos[caller_idx].estado = PROC_BLOQUEADO;
  // não está na fila enquanto bloqueado
  self->processos[caller_idx].in_queue = 0;
  // libera CPU para escalonar outro processo
  self->idx_corrente = -1;
}


// ---------------------------------------------------------------------
// CARGA DE PROGRAMA {{{1
// ---------------------------------------------------------------------

// carrega o programa na memória
// retorna o endereço de carga ou -1
static int so_carrega_programa(so_t *self, char *nome_do_executavel)
{
  // programa para executar na nossa CPU
  programa_t *prog = prog_cria(nome_do_executavel);
  if (prog == NULL) {
    console_printf("Erro na leitura do programa '%s'\n", nome_do_executavel);
    return -1;
  }
  
  int end_ini = prog_end_carga(prog);
  int end_fim = end_ini + prog_tamanho(prog);

  for (int end = end_ini; end < end_fim; end++) {
    if (mem_escreve(self->mem, end, prog_dado(prog, end)) != ERR_OK) {
      console_printf("Erro na carga da memória, endereco %d\n", end);
      return -1;
    }
  }

  prog_destroi(prog);
  console_printf("SO: carga de '%s' em %d-%d", nome_do_executavel, end_ini, end_fim);
  return end_ini;
}


// ---------------------------------------------------------------------
// ACESSO À MEMÓRIA DOS PROCESSOS {{{1
// ---------------------------------------------------------------------

// copia uma string da memória do simulador para o vetor str.
// retorna false se erro (string maior que vetor, valor não char na memória,
//   erro de acesso à memória)
// t2: deveria verificar se a memória pertence ao processo
static bool copia_str_da_mem(int tam, char str[tam], mem_t *mem, int ender)
{
  for (int indice_str = 0; indice_str < tam; indice_str++) {
    int caractere;
    if (mem_le(mem, ender + indice_str, &caractere) != ERR_OK) {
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
