/* helpers.h - the small helpers that several files of os/ share, all inline */
#ifndef HELPERS_H
#define HELPERS_H

/* a line of the data cache written back */
static inline void dc_clean(uint32_t a)
{
	__asm__ volatile("mcr p15, 0, %0, c7, c10, 1" : : "r"(a) : "memory");
}

/* dsb, dmb */
static inline void barriers(void)
{
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("dmb sy" : : : "memory");
}

/* interrupts masked; returns the state to give back to irq_restore() */
static inline uint32_t irq_off(void)
{
	uint32_t o, t;

	__asm__ volatile("mrs %0, apsr\n\torr %1, %0, #0x80\n\tmsr cpsr_c, %1" : "=&r"(o), "=&r"(t) : : "memory");
	return o;
}

static inline void irq_restore(uint32_t o)
{
	__asm__ volatile("msr cpsr_c, %0" : : "r"(o) : "memory", "cc");
}

/* the DSP instructions of the same name */
static inline int32_t smuad(uint32_t a, uint32_t b)
{
	int32_t r;

	__asm__("smuad %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
	return r;
}

static inline int32_t smusdx(uint32_t a, uint32_t b)
{
	int32_t r;

	__asm__("smusdx %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
	return r;
}

static inline int32_t qsub(int32_t a, int32_t b)
{
	int32_t r;

	__asm__("qsub %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
	return r;
}

/* two halves in a word */
static inline uint32_t pk(int32_t a, int32_t b)
{
	return ((uint32_t)a & 0xFFFF) | ((uint32_t)b << 16);
}

/* sign of a byte */
static inline int32_t s8(uint32_t x)
{
	return x >= 0x80 ? (int32_t)x - 0x100 : (int32_t)x;
}

/* unaligned little-endian reads */
static inline uint32_t u16le(uint32_t a)
{
	return R8(a) | R8(a + 1) << 8;
}

static inline uint32_t u32(uint32_t p)
{
	return R8(p) | R8(p + 1) << 8 | R8(p + 2) << 16 | (uint32_t)R8(p + 3) << 24;
}

/* x is one of the 5 GHz channels a, a + 4... b */
static inline int chan_from_to(uint32_t x, uint32_t a, uint32_t b)
{
	return x - a <= b - a && ((x - a) & 3) == 0;
}

/* the centre of the block of n = 8, 16 or 32 channel numbers (40, 80, 160 MHz) that holds the channel x; the blocks start at 36, 149 and 184 */
static inline uint32_t chan_centre(uint32_t x, uint32_t n)
{
	uint32_t d = x - (x >= 184 ? 184 : x >= 149 ? 149 : 36);

	return x - (d & (n - 1)) + n / 2 - 2;
}

/* signed division of the ROM */
static inline int32_t sdiv(int32_t n, int32_t d)
{
	return STOCK(ROM_DIVIDE_SIGNED, int32_t (*)(int32_t, int32_t))(n, d);
}

/* n bytes of zero */
static inline void zfill(uint32_t d, uint32_t n)
{
	os_memset_lib((uint8_t *)(uintptr_t)d, n, 0);
}

/* a register of the bank: the bits of keep kept, those of set raised */
static inline void bank_rmw(uint32_t n, uint32_t m, uint32_t o)
{
	os_bank_write(n, (os_bank_read(n) & m) | o);
}

/* the same for an indirect register */
static inline void reg_rmw(uint32_t a, uint32_t keep, uint32_t set)
{
	os_reg_write(a, (os_reg_read(a) & keep) | set);
}

/* until one of the bits rises / until they are all down */
static inline void wait_set(uint32_t a, uint32_t mask)
{
	while (!(os_reg_read(a) & mask))
		;
}

static inline void wait_clear(uint32_t reg, uint32_t mask)
{
	while (os_reg_read(reg) & mask)
		;
}

#endif
