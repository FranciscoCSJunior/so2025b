; ex_rand10.asm
; Lê 10 valores do dispositivo rand e imprime-os no terminal

; dispositivos
TELA    DEFINE 2
TELAOK  DEFINE 3

; novo dispositivo rand (deve corresponder a D_RAND em dispositivos.h)
RND     DEFINE 18

         ; inicializa X = 0
         CARGI 0
         TRAX

; laço de leitura de 10 valores
read_loop
         LE RND
         ARMX vals   ; mem[vals + X] = A
         INCX
         CPXA
         SUB ten
         DESVN read_loop

; imprimir os 10 valores
         CARGI 0
         TRAX
print_loop
         CARGX vals
         CHAMA escint
         INCX
         CPXA
         SUB ten
         DESVN print_loop

         PARA

; --- funcoes para escrever na tela e imprimir inteiros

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

; constantes usadas por escint
dez     valor 10
nove    valor 9
a_zero  valor '0'
a_menos valor '-'

; dados
vals    espaco 10
ten     valor 10

; fim
         PARA
