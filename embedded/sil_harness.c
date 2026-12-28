#define _POSIX_C_SOURCE 199309L
#include <stdio.h>
#include <time.h>
#include "fsw_adcs_step.h"
#include "fsw_adcs_step_initialize.h"
#include "fsw_adcs_step_terminate.h"

#define SIL_STEPS 2000
#define IN_DOUBLES 136
#define OUT_DOUBLES 103
#define BENCH_REPS 20

static double g_in[SIL_STEPS][IN_DOUBLES];
static double g_out[SIL_STEPS][OUT_DOUBLES];

static void run_step(const double *in, double *out) {
    fsw_adcs_step(
        in[0], in[1],
        &in[2], &in[6], &in[9], &in[12],
        &in[93], &in[96],
        &in[99], &in[102], in[105],
        &in[106], in[110],
        &in[111], &in[114],
        in[117],
        &in[118], in[121], in[122],
        in[123], in[124], in[125], in[126],
        in[127], in[128],
        in[129], in[130], in[131], in[132], in[133], in[134], in[135],
        &out[0], &out[4], &out[7], &out[10],
        &out[91], &out[92], &out[95],
        &out[98], &out[99], &out[102]);
}

int main(int argc, char **argv) {
    FILE *fin = NULL;
    FILE *fout = NULL;
    size_t n_expected = (size_t)SIL_STEPS * (size_t)IN_DOUBLES;
    size_t n_read = 0;
    size_t n_written = 0;
    struct timespec t0, t1;
    double elapsed_us = 0.0;
    double us_per_step = 0.0;
    int k = 0;
    int rep = 0;

    if (argc < 3) {
        fprintf(stderr, "Usage: %s <inputs.bin> <outputs.bin>\\n", argv[0]);
        return 1;
    }

    fin = fopen(argv[1], "rb");
    if (!fin) {
        fprintf(stderr, "Failed to open input file: %s\\n", argv[1]);
        return 2;
    }
    n_read = fread(g_in, sizeof(double), n_expected, fin);
    fclose(fin);
    if (n_read != n_expected) {
        fprintf(stderr, "Short read: got %zu, expected %zu doubles\\n", n_read, n_expected);
        return 3;
    }

    fsw_adcs_step_initialize();
    /* Warmup pass (also captures exact step-by-step outputs) */
    for (k = 0; k < SIL_STEPS; ++k) {
        run_step(g_in[k], g_out[k]);
    }

    /* Timed benchmark passes (zero I/O inside timed region) */
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (rep = 0; rep < BENCH_REPS; ++rep) {
        for (k = 0; k < SIL_STEPS; ++k) {
            run_step(g_in[k], g_out[k]);
        }
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);

    fsw_adcs_step_terminate();
    elapsed_us = (double)(t1.tv_sec - t0.tv_sec) * 1.0e6 +
                 (double)(t1.tv_nsec - t0.tv_nsec) * 1.0e-3;
    us_per_step = elapsed_us / ((double)BENCH_REPS * (double)SIL_STEPS);

    fout = fopen(argv[2], "wb");
    if (!fout) {
        fprintf(stderr, "Failed to open output file: %s\\n", argv[2]);
        return 4;
    }
    n_written = fwrite(g_out, sizeof(double), (size_t)SIL_STEPS * (size_t)OUT_DOUBLES, fout);
    fclose(fout);
    if (n_written != (size_t)SIL_STEPS * (size_t)OUT_DOUBLES) {
        fprintf(stderr, "Short write to output file\\n");
        return 5;
    }

    printf("SIL_C_US_PER_STEP=%.6f\\n", us_per_step);
    return 0;
}
