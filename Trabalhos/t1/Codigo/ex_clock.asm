; ex_clock.asm
; Imprime o número de instruções executadas e os segundos de execução
; a cada segundo

; dispositivos
TELA    DEFINE 2
TELAOK  DEFINE 3

; relógio
DEV_INS DEFINE 16
DEV_REAL DEFINE 17

LIMPA   DEFINE 10

         ; inicializa prev_sec e start_sec com o segundo atual
         LE DEV_REAL
         ARMM cur_ms
         CARGM cur_ms
         DIV MIL
         ARMM cur_sec
         CARGM cur_sec
         ARMM prev_sec
         CARGM cur_sec
         ARMM start_sec

laco     ; lê milisegundos e converte para segundos
         LE DEV_REAL
         ARMM cur_ms
         CARGM cur_ms
         DIV MIL
         ARMM cur_sec

         ; se cur_sec == prev_sec, não imprimir
         CARGM cur_sec
         SUB prev_sec
         DESVZ laco

         ; imprimir número de instruções executadas
         LE DEV_INS
         CHAMA escint

         ; imprime espaço (escint já imprime um espaço ao final)

         ; imprimir segundos decorrido desde o inicio
         CARGM cur_sec
         SUB start_sec
         CHAMA escint

         ; não imprimir LIMPA (newline) — limpa a linha na console

         ; atualiza prev_sec = cur_sec
         CARGM cur_sec
         ARMM prev_sec

         ; terminou: para o programa após imprimir uma vez
         DESV fim_prog

; --- rotinas para escrever na tela e imprimir inteiros (adaptadas de ex5.asm)

; função para escrever um char (em A) na tela
escch   espaco 1
        armm ec_tmp
ec_1
        LE TELAOK
        DESVZ ec_1
        CARGM ec_tmp
        ESCR TELA
        RET escch
ec_tmp  espaco 1

; escreve o valor de A no terminal, em decimal
escint  espaco 1
        ; ei_num = A
        ARMM ei_num
        ; if ei_num > 0 goto ei_pos
        DESVP ei_pos
        ; if ei_num < 0 goto ei_neg
        DESVN ei_neg
        ; print '0'; goto ei_f
        CARGM a_zero
        CHAMA escch
        DESV ei_f
ei_neg
        ; escnum = -escnum
        NEG
        ARMM ei_num
        ; print '-'
        CARGM a_menos
        CHAMA escch
ei_pos
        ; faz ei_mul ser a maior potência de 10 <= ei_num
        ; ei_mul = 1
        CARGI 1
        ARMM ei_mul
ei_1
        ; if ei_mul == ei_num goto ei_3
        CARGM ei_mul
        SUB ei_num
        DESVZ ei_3
        ; if ei_mul > ei_num goto ei_2
        DESVP ei_2
        ; ei_mul *= 10
        CARGM ei_mul
        MULT dez
        ARMM ei_mul
        ; goto ei_1
        DESV ei_1
ei_2
        ; ei_mul /= 10
        CARGM ei_mul
        DIV dez
        ARMM ei_mul
ei_3
        ; print (ei_num/ei_mul) % 10 + '0'
        CARGM ei_num
        DIV ei_mul
        RESTO dez
        SOMA a_zero
        CHAMA escch
        ; ei_mul /= 10
        CARGM ei_mul
        DIV dez
        ARMM ei_mul
        ; if ei_mul > 0 goto ei_3
        DESVP ei_3
ei_f
        ; print ' '
        CARGI ' '
        CHAMA escch
        ; return
        RET escint

ei_num  espaco 1
ei_mul  espaco 1

; escreve a string apontada por A
escstr  espaco 1
        ; es_x=X; X=A
        TRAX
        ARMM es_x
es_1
        ; if mem[X] == \0, goto es_f
        CARGX 0
        DESVZ es_f
        ; print mem[X]
        CHAMA escch
        ; x++; goto es_1
        INCX
        DESV es_1
es_f
        ; X=es_x
        CARGM es_x
        TRAX
        RET escstr
es_x    espaco 1

; constantes usadas por escint
dez     valor 10
nove    valor 9
a_zero  valor '0'
a_menos valor '-'

; variáveis
MIL     VALOR 1000

; variáveis
prev_sec espaco 1
cur_ms   espaco 1
cur_sec  espaco 1
start_sec espaco 1

; duração em segundos
DUR      valor 10

; fim do programa (não alcançado)
fim_prog PARA
