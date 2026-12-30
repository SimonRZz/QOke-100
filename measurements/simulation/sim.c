// Host driver: analytic I/Q (float32 pairs, 8 kHz) on stdin -> updates on stdout
// as int32 freq_units, uint16 pa_code (packed 8 bytes). usage: sim <rate> <code_full> [min_amp]
#include <stdio.h>
#include <stdlib.h>
#include "lr_polar.h"
int main(int argc, char **argv)
{
    if (argc < 3) return 2;
    lr_polar_cfg c;
    lr_polar_defaults(&c, (uint32_t)atoi(argv[1]), (uint16_t)atoi(argv[2]));
    if (argc > 3) c.min_amp = (float)atof(argv[3]);
    lr_polar p;
    if (!lr_polar_init(&p, &c)) return 1;
    float iq[2];
    lr_polar_out o[64];
    while (fread(iq, sizeof(float), 2, stdin) == 2) {
        size_t n = lr_polar_push(&p, iq[0], iq[1], o, 64);
        for (size_t k = 0; k < n; k++) {
            fwrite(&o[k].freq_units, 4, 1, stdout);
            uint32_t a = o[k].pa_code;
            fwrite(&a, 4, 1, stdout);
        }
    }
    fprintf(stderr, "clamped=%u frozen=%u\n", p.clamped, p.frozen);
    return 0;
}
