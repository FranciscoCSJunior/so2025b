// so.h
// sistema operacional
// simulador de computador
// so25b

#ifndef SO_H
#define SO_H

typedef struct so_t so_t;

#include "memoria.h"
#include "cpu.h"
#include "es.h"
#include "console.h" // só para uma gambiarra

// número máximo de processos que o SO suporta na tabela (valor inicial)
#define SO_MAX_PROCESSOS 64

// estados possíveis de um processo
typedef enum {
	PROC_MORTO = 0,
	PROC_PRONTO,
	PROC_EXECUTANDO,
	PROC_BLOQUEADO
} proc_estado_t;

// descrição de um processo (entrada da tabela de processos)
// contém os registradores essenciais e identificadores de I/O
typedef struct proc_t {
	int pid;           // identificador único do processo (número de série)
	proc_estado_t estado; // estado atual do processo
	int regA;          // cópia do registrador A
	int regPC;         // cópia do registrador PC
	int regX;          // cópia do registrador X
	int regERRO;       // cópia do registrador de erro (se houver)
	int dev_entrada;   // dispositivo de entrada associado a este processo
	int dev_saida;     // dispositivo de saída associado a este processo
	/* Parte II: bloqueio e pendências */
	int waiting_pid;   // pid que este processo está esperando (0 se nenhum)
	int pending_es_op; // 0 = nenhuma, 1 = LE pendente, 2 = ESCR pendente
	int pending_es_data; // dado a escrever (para ESCR) ou lugar para ler
	int in_queue;       // 1 se está na fila de prontos
	double prio;        // prioridade do processo (0..1, menor é mais prioridade)
	int quantum;        // quantum deste processo (em nº de interrupções)
	/* métricas por processo (medidas em ticks de relógio) */
	int created_tick;   // tick em que foi criado
	int end_tick;       // tick em que terminou
	int num_preempcoes; // número de preempções sofridas
	int entries_pronto; // número de vezes que entrou em PRONTO
	int entries_bloqueado; // vezes que entrou em BLOQUEADO
	int entries_exec;   // vezes que entrou em EXECUTANDO
	long long time_pronto; // tempo total em estado PRONTO (instruções)
	long long time_bloqueado; // tempo total em BLOQUEADO (instruções)
	long long time_exec; // tempo total em EXECUTANDO (instruções)
	int last_state_tick; // último tick em que entrou no estado atual
	int last_scheduled_tick; // tick em que foi escalonado para executar
	int last_unblock_tick; // tick em que foi desbloqueado (para resposta)
	long long response_time_accum; // soma de tempos de resposta (instruções)
	int response_count;  // quantos tempos de resposta somados
	// campos adicionais serão adicionados nas próximas etapas (pid_serial, métricas, tempos...)
} proc_t;

so_t *so_cria(cpu_t *cpu, mem_t *mem, es_t *es, console_t *console);
void so_destroi(so_t *self);
void so_set_scheduler_mode(so_t *self, int mode);

// Chamadas de sistema
// Uma chamada de sistema é realizada colocando a identificação da
//   chamada (um dos valores abaixo) no registrador A e executando a
//   instrução CHAMAS, que causa uma interrupção do tipo IRQ_SISTEMA.

// Chamadas para entrada e saída
// Cada processo tem um dispositivo (ou arquivo) corrente de entrada
//   e um de saída. As chamadas de sistema para leitura e escrita são
//   realizadas nesses dispositivos.
// Outras chamadas (não definidas) abrem e fecham arquivos, e definem
//   qual dos arquivos abertos é escolhido para ser o de entrada ou
//   saída correntes.


// lê um caractere do dispositivo de entrada do processo
// retorna em A: o caractere lido ou um código de erro negativo
#define SO_LE          1

// escreve um caractere no dispositivo de saída do processo
// recebe em X o caractere a escrever
// retorna em A: 0 se OK ou um código de erro negativo
#define SO_ESCR        2

// #define SO_ABRE        3
// #define SO_FECHA       4
// #define SO_SEL_LE      5
// #define SO_SEL_ESCR    6


// Chamadas para gerenciamento de processos
// O sistema cria um processo automaticamente na sua inicialização,
//   para executar um programa inicial. Esse processo deve criar
//   outros processos para executar outros programas, se for o caso.
// Existem chamadas de sistema para criar um processo, para matar um
//   processo e para um processo se matar.
// Cada processo é identificado por um número (pid). O processo criado
//   automaticamente tem o pid 1, o segundo processo criado tem o
//   pid 2 etc.

// cria um processo novo, para executar um determinado programa
// os caracteres que compõem o nome do arquivo que contém o programa
//   a ser executado pelo novo processo estão na memória do processo
//   que realiza esta chamada, a partir da posição em X até antes
//   da posição que contém um valor 0.
// retorna em A: pid do processo criado, ou código de erro negativo
#define SO_CRIA_PROC   7

// mata um processo
// recebe em X o pid do processo a matar ou 0 para o processo chamador
// retorna em A: 0 se OK ou um código de erro negativo
#define SO_MATA_PROC   8

// espera um processo terminar
// recebe em X o pid do processo a esperar
// retorna em A: 0 se OK ou um código de erro negativo
// bloqueia o processo chamador até que o processo com o pid informado termine
// retorna sem bloquear, com erro, se não existir processo com esse pid
#define SO_ESPERA_PROC 9

// scheduler modes
#define SCHED_RR 0
#define SCHED_PRIO 1

#endif // SO_H
