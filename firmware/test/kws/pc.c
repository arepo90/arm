// PC side of the voice comparison: the same pipeline (pipe.h) on a raw 48 kHz int16 file.
//   pc <audio48k.raw>   prints the R lines test/hw/kws.c prints on the Teensy
#include <stdlib.h>

#include "pipe.h"

static void out(const char *line) { fputs(line, stdout); }

int main(int argc, char **argv) {
  FILE *f = argc > 1 ? fopen(argv[1], "rb") : NULL;
  if (!f) return 1;
  pipe_init();
  int16_t x[128];
  while (fread(x, 2, 128, f) == 128) pipe_block(x);
  return 0;
}
