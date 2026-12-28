#define _POSIX_C_SOURCE 200112L
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "fsw_adcs_step.h"
#include "fsw_adcs_step_initialize.h"
#include "fsw_adcs_step_terminate.h"

#define IN_DOUBLES    136
#define OUT_DOUBLES   103
#define LINE_BUF_SIZE 32768
#define OUT_BUF_SIZE  32768

/* Static buffers: zero dynamic heap allocations in initialization or step loop */
static char   g_line[LINE_BUF_SIZE];
static char   g_outbuf[OUT_BUF_SIZE];
static double g_in[IN_DOUBLES];
static double g_out[OUT_DOUBLES];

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

static int parse_doubles(const char *buf, double *vals, int expected) {
    const char *p = buf;
    char *endptr = NULL;
    int i;

    for (i = 0; i < expected; ++i) {
        while (*p && isspace((unsigned char)*p)) {
            ++p;
        }
        if (*p == '\0') {
            return i;
        }
        vals[i] = strtod(p, &endptr);
        if (endptr == p) {
            return -1;
        }
        p = endptr;
    }

    while (*p && isspace((unsigned char)*p)) {
        ++p;
    }
    if (*p != '\0') {
        return expected + 1;
    }
    return expected;
}

static int is_blank_line(const char *buf) {
    const char *p = buf;
    while (*p) {
        if (!isspace((unsigned char)*p)) {
            return 0;
        }
        ++p;
    }
    return 1;
}

static void warmup_icache(void) {
    int i;
    memset(g_in, 0, sizeof(g_in));
    g_in[1] = 0.1;                      /* dt */
    g_in[2] = 1.0;                      /* q_prev = [1,0,0,0] */
    for (i = 0; i < 9; ++i) {
        g_in[12 + i * 10] = 1.0e-3;     /* P_prev diag */
    }
    g_in[93] = 20.0; g_in[94] = 5.0; g_in[95] = -30.0; /* B_meas_uT */
    g_in[96] = 20.0; g_in[97] = 5.0; g_in[98] = -30.0; /* H_orb_uT */
    g_in[99] = 1.0;  g_in[102] = 1.0; g_in[105] = 1.0; /* sun_meas, sun_orb, sun_valid */
    g_in[106] = 1.0; g_in[110] = 1.0;                  /* q_st_meas, st_valid */
    g_in[117] = 2.0;                                   /* mode_cmd = nadir */
    g_in[118] = 2.1e-3; g_in[119] = 2.0e-3; g_in[120] = 1.9e-3; /* J_diag */
    g_in[121] = 0.00110394;                            /* w_orbit */
    g_in[123] = 0.3; g_in[124] = 0.0175; g_in[125] = 1e-4; g_in[126] = 8e-4;
    g_in[127] = 3.5; g_in[128] = 100.0;
    g_in[129] = 2e-5; g_in[130] = 2.2e-4; g_in[131] = 1.2e-3; g_in[132] = 1.5e-3;
    g_in[133] = 1e-3; g_in[134] = 15e-3; g_in[135] = 0.2;
    /* Warm both B-dot and Nadir + MEKF + linear solver paths */
    run_step(g_in, g_out);
    g_in[117] = 1.0;
    run_step(g_in, g_out);
}

int main(void) {
    struct timespec t0, t1;
    double c_us = 0.0;
    int n_parsed = 0;
    int i = 0;
    int pos = 0;
    int written = 0;
    size_t len = 0;

    fsw_adcs_step_initialize();
    warmup_icache();

    while (fgets(g_line, (int)sizeof(g_line), stdin) != NULL) {
        len = strlen(g_line);
        if (len == sizeof(g_line) - 1 && g_line[len - 1] != '\n') {
            /* Drain remainder of oversized line */
            int ch;
            while ((ch = fgetc(stdin)) != '\n' && ch != EOF) {
                /* discard */
            }
            fprintf(stdout, "ERR line_too_long\n");
            fflush(stdout);
            continue;
        }

        if (is_blank_line(g_line)) {
            continue;
        }

        n_parsed = parse_doubles(g_line, g_in, IN_DOUBLES);
        if (n_parsed != IN_DOUBLES) {
            fprintf(stdout, "ERR expected_%d_doubles_got_%d\n", IN_DOUBLES, n_parsed);
            fflush(stdout);
            continue;
        }

        clock_gettime(CLOCK_MONOTONIC, &t0);
        run_step(g_in, g_out);
        clock_gettime(CLOCK_MONOTONIC, &t1);

        c_us = (double)(t1.tv_sec - t0.tv_sec) * 1.0e6 +
               (double)(t1.tv_nsec - t0.tv_nsec) * 1.0e-3;

        pos = 0;
        for (i = 0; i < OUT_DOUBLES; ++i) {
            written = snprintf(
                g_outbuf + pos,
                sizeof(g_outbuf) - (size_t)pos,
                (i == 0) ? "%.17g" : " %.17g",
                g_out[i]);
            if (written < 0 || (size_t)written >= sizeof(g_outbuf) - (size_t)pos) {
                pos = -1;
                break;
            }
            pos += written;
        }

        if (pos >= 0) {
            written = snprintf(
                g_outbuf + pos,
                sizeof(g_outbuf) - (size_t)pos,
                " %.17g\n",
                c_us);
            if (written < 0 || (size_t)written >= sizeof(g_outbuf) - (size_t)pos) {
                pos = -1;
            } else {
                pos += written;
            }
        }

        if (pos < 0) {
            fprintf(stdout, "ERR output_buffer_overflow\n");
        } else {
            fwrite(g_outbuf, 1, (size_t)pos, stdout);
        }
        fflush(stdout);
    }

    fsw_adcs_step_terminate();
    return 0;
}
