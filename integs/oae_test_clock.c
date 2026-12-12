// SPDX-License-Identifier: LGPL-2.1-or-later
// Linux integration test interposer. Never forward a clock read or write to
// the kernel. The Python harness verifies that this library loaded first.
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/timex.h>
#include <time.h>

static int deny;

__attribute__((constructor)) static void mark_loaded(void)
{
    FILE *file = fopen(getenv("OAE_TEST_WRITES"), "w");
    if (!file)
        abort();
    fclose(file);
}

int adjtimex(struct timex *tx)
{
    long now;
    int synced;
    FILE *file = fopen(getenv("OAE_TEST_TIME"), "r");
    if (!file || tx->modes || fscanf(file, "%ld %d %d", &now, &synced, &deny) != 3)
        abort();
    fclose(file);
    tx->time.tv_sec = now;
    tx->status = synced ? 0 : STA_UNSYNC;
    return synced ? TIME_OK : TIME_ERROR;
}

int clock_settime(clockid_t id, const struct timespec *target)
{
    if (id != CLOCK_REALTIME || target->tv_nsec < 0 || target->tv_nsec >= 1000000000)
        abort();
    if (deny)
    {
        errno = EPERM;
        return -1;
    }
    FILE *file = fopen(getenv("OAE_TEST_WRITES"), "a");
    if (!file)
        abort();
    fprintf(file, "%ld.%09ld\n", (long)target->tv_sec, target->tv_nsec);
    fclose(file);
    return 0;
}
