/* Leaving: USB off politely, and starting BOOT.BIN again from the card.
 *
 * A new BOOT.BIN cannot be loaded over a program running where it goes, so
 * it goes to the staging area first, and a copy loop (tramp.S) run from
 * RAM_TRAMP copies it into place and jumps to it. Nothing is reset: a reset
 * would start the stock firmware, as the hook starts the card only after a
 * press of POWER. The word REMOTE_STAY tells the new BOOT.BIN to stay in
 * remote mode (start_boot), or to start APP.BIN at once (start_boot_run:
 * "restart", which works over the network as well). */
#include "board.h"
#include "mmu.h"
#include "remote.h"
#include "usb.h"

#define LINGER (100 * TICKS_PER_MS)
#define TRAMP  ((uint32_t *)RAM_TRAMP)

extern const uint32_t tramp_start[], tramp_end[];

/* Windows drops what a program has not read yet when the device goes: the
 * last words sent, then a moment for the host to read them */
void remote_leave_usb(void)
{
    usb_flush(100);
    for (uint32_t t = ticks(); ticks() - t < LINGER;)
        usb_poll();
    usb_stop();
}

static const struct header *staged_h;

int stage_boot(void)
{
    staged_h = load_file("BOOT.BIN", STAGE, STAGE_MAX, BOOT_MAX);
    return staged_h != 0;
}

static void jump_staged(const struct header *h, const char *why, uint32_t magic)
{
    int n = 0;
    void (*tramp)(const void *, void *, uint32_t, uint32_t) = (void *)TRAMP;

    if (!h)
        return;
    __asm__ volatile("cpsid if");       /* whatever ran, it stops here */
    for (int c = 0; c < 16; c++)
        REG32((c < 8 ? 0xE8200028u : 0xE8200428u) + 0x40u * (c & 7)) = 0x2 | 0x8;  /* CLREN, SWRST */
    mmu_off();                          /* the staged image in RAM, caches off */
    for (const uint32_t *p = tramp_start; p < tramp_end; p++)
        TRAMP[p - tramp_start] = *p;
    if (why)
        for (; n < REMOTE_WHY_SIZE - 1 && why[n]; n++)
            REMOTE_WHY[n] = why[n];
    REMOTE_WHY[n] = 0;
    REMOTE_STAY = magic;
    __asm__ volatile("dsb\n\tisb");
    tramp(STAGE + 512, (void *)h->load, (h->size + 3) / 4, h->entry);
}

void start_boot_staged(void)
{
    jump_staged(staged_h, 0, REMOTE_RUN_MAGIC);
}

static void boot_again(const char *why, uint32_t magic)
{
    const struct header *h = load_file("BOOT.BIN", STAGE, STAGE_MAX, BOOT_MAX);

    if (!h)
        return;
    say("starting BOOT.BIN, %lu bytes at %08lx\n", h->size, h->load);
    remote_leave_usb();
    jump_staged(h, why, magic);
}

void start_boot(const char *why)
{
    boot_again(why, REMOTE_STAY_MAGIC);
}

void start_boot_run(void)
{
    boot_again(0, REMOTE_RUN_MAGIC);
}
