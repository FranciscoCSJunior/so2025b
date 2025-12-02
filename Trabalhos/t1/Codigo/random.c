// random.c
// dispositivo que fornece um número aleatório a cada leitura

#include "random.h"

#include <stdlib.h>
#include <time.h>
#include <assert.h>

struct random_t {
  // nenhum estado necessário por enquanto
  unsigned int seed;
};

random_t *random_cria(void)
{
  random_t *self = malloc(sizeof(random_t));
  assert(self != NULL);
  self->seed = (unsigned int)time(NULL);
  srand(self->seed);
  return self;
}

void random_destroi(random_t *self)
{
  free(self);
}

// leitura: devolve um número aleatório entre 1 e 100 (inclusive)
err_t random_leitura(void *disp, int id, int *pvalor)
{
  (void) disp; (void) id;
  if (pvalor == NULL) return ERR_OP_INV;
  *pvalor = (rand() % 100) + 1;
  return ERR_OK;
}
