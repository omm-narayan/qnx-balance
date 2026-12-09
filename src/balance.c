/* qnx-balance: 1 kHz real-time balance controller + timing benchmark.
 * Plant: wheeled inverted pendulum (linearised, simulated, RK-free Euler @ 10 kHz substeps).
 * Controller: PID on pitch angle, run in a fixed 1 kHz loop with absolute-time sleeps.
 * Portable POSIX: builds for QNX 8.0 (qcc) and Linux (gcc). Logs per-cycle wake-up jitter.
 * Original work for the QNX Global Hackathon. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>
#include <sched.h>
#include <pthread.h>
#ifdef __QNX__
#include <sys/neutrino.h>
#endif

#define PERIOD_NS 1000000L          /* 1 kHz control period */
#define SUBSTEPS  10                /* plant integration steps per control cycle */

typedef struct { double theta, omega; } Plant;   /* pitch (rad), pitch rate */
typedef struct { double kp, ki, kd, integ, prev_err; } Pid;

static void plant_step(Plant *p, double torque, double dt) {
    const double g = 9.81, l = 0.25, damping = 0.02, gain = 6.0;
    double acc = (g / l) * sin(p->theta) - damping * p->omega + gain * torque;
    p->omega += acc * dt;
    p->theta += p->omega * dt;
}
static double pid_step(Pid *c, double err, double dt) {
    c->integ += err * dt;
    if (c->integ > 1.0) c->integ = 1.0; else if (c->integ < -1.0) c->integ = -1.0;
    double d = (err - c->prev_err) / dt; c->prev_err = err;
    double u = c->kp * err + c->ki * c->integ + c->kd * d;
    return u > 10 ? 10 : (u < -10 ? -10 : u);
}
static long ts_diff_ns(struct timespec a, struct timespec b) {
    return (a.tv_sec - b.tv_sec) * 1000000000L + (a.tv_nsec - b.tv_nsec);
}
static int cmp_long(const void *a, const void *b) {
    long x = *(const long*)a, y = *(const long*)b; return (x > y) - (x < y);
}
int main(int argc, char **argv) {
    int seconds = argc > 1 ? atoi(argv[1]) : 10;
    const char *csv = argc > 2 ? argv[2] : NULL;
    int rt = argc > 3 ? atoi(argv[3]) : 1;       /* 1 = request SCHED_FIFO */
    long n = (long)seconds * 1000000000L / PERIOD_NS;
    long *jit = malloc(n * sizeof(long));
    double *th = malloc(n * sizeof(double));
    if (!jit || !th) return 1;
    if (rt) {
        struct sched_param sp = { .sched_priority = 50 };
        if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0)
            fprintf(stderr, "note: SCHED_FIFO not granted (need root on Linux)\n");
    }
#ifdef __QNX__
    { /* QNX default tick is 1 ms: ask for a 100 us system tick so 1 kHz wakeups are precise */
        struct _clockperiod cp = { 100000, 0 };
        if (ClockPeriod(CLOCK_REALTIME, &cp, NULL, 0) != 0)
            fprintf(stderr, "note: ClockPeriod not granted (need root), 1 ms tick in use\n");
    }
#endif
    Plant p = { 0.15, 0.0 };                      /* start 8.6 deg off vertical */
    Pid c = { 60.0, 20.0, 8.0, 0, 0 };
    struct timespec next, now;
    clock_gettime(CLOCK_MONOTONIC, &next);
    for (long i = 0; i < n; i++) {
        next.tv_nsec += PERIOD_NS;
        if (next.tv_nsec >= 1000000000L) { next.tv_nsec -= 1000000000L; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        clock_gettime(CLOCK_MONOTONIC, &now);
        jit[i] = ts_diff_ns(now, next);           /* wake-up latency vs ideal time, ns */
        double u = pid_step(&c, 0.0 - p.theta, PERIOD_NS / 1e9);
        for (int s = 0; s < SUBSTEPS; s++) plant_step(&p, u, PERIOD_NS / 1e9 / SUBSTEPS);
        th[i] = p.theta;
    }
    long *srt = malloc(n * sizeof(long)); memcpy(srt, jit, n * sizeof(long));
    qsort(srt, n, sizeof(long), cmp_long);
    double sum = 0; for (long i = 0; i < n; i++) sum += jit[i];
    double maxth = 0; for (long i = n/2; i < n; i++) if (fabs(th[i]) > maxth) maxth = fabs(th[i]);
    printf("cycles=%ld period=1000us\n", n);
    printf("jitter_us mean=%.1f p50=%.1f p99=%.1f p99.9=%.1f max=%.1f\n",
           sum / n / 1e3, srt[n/2]/1e3, srt[(long)(n*0.99)]/1e3, srt[(long)(n*0.999)]/1e3, srt[n-1]/1e3);
    printf("balance: final_theta=%.5f rad, max|theta| over 2nd half=%.5f rad (%s)\n",
           p.theta, maxth, maxth < 0.01 ? "BALANCED" : "FALLING");
    if (csv) { FILE *f = fopen(csv, "w"); if (f) { fprintf(f, "cycle,jitter_ns,theta\n");
        for (long i = 0; i < n; i++) fprintf(f, "%ld,%ld,%.6f\n", i, jit[i], th[i]); fclose(f); } }
    return 0;
}
