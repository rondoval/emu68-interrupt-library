/* SPDX-License-Identifier: MPL-2.0 */
/*
 * model.h - what LogicInterrupt puts under the modules: the registers of a GIC, of the
 * RP1s, of the MIP blocks and of a Pi 3's ARM control block as RAM (model.c), what the harness's fake exec lacks
 * to load a module (loader.c), and a client of the old gic400.library (legacy.c).
 */
#ifndef INTERRUPT_LOGIC_MODEL_H
#define INTERRUPT_LOGIC_MODEL_H

#include <exec/types.h>

struct ExecBase;
struct Interrupt;
struct Library;

#define MODEL_PAGE_BYTES 4096u
#define MODEL_RP1S 2u		   /* how many RP1s have registers */
#define MODEL_MIPS 2u		   /* how many MIP blocks have */
#define MODEL_NO_LINE 1023u	   /* what the GIC's acknowledge register reads without a line */
#define MODEL_GIC_LINES 320u   /* what the GIC says it has: a Pi 5's count */
#define MODEL_QUEUE 4u		   /* lines that can ring in one pass */
#define MODEL_ARMCTRL_LINES 96u /* the lines of a Pi 3's ARM control block, three banks of 32 */

/* The two blocks of a Pi 3 that bcm2836-armctrl-ic.intc asks the tree for. */
enum ModelArmctrlBlock
{
	MODEL_ARMCTRL_BLOCK, /* the ARM control block */
	MODEL_ARMCTRL_LOCAL, /* the local controller of the cores */
	MODEL_ARMCTRL_BLOCKS,
};

/* What a write to an RP1's registers was, as the calls of logic.h record it. */
enum ModelCall
{
	MODEL_RP1_SET = 16, /* LOGIC_CALL_PROGRAM: through the "set" copy; target the line, value the bits */
	MODEL_RP1_CLEAR,	/* through the "clear" copy */
	MODEL_RP1_WHOLE,	/* the register itself, which no module may write */
	MODEL_CALL_PROGRAM, /* the first kind of the program's own */
};

/* model.c: the registers */
extern UBYTE model_gicd[MODEL_PAGE_BYTES];
extern UBYTE model_gicc[MODEL_PAGE_BYTES];
extern UBYTE model_rp1[MODEL_RP1S][MODEL_PAGE_BYTES];
extern UBYTE model_mip[MODEL_MIPS][MODEL_PAGE_BYTES];
extern UBYTE model_armctrl[MODEL_ARMCTRL_BLOCKS][MODEL_PAGE_BYTES];

APTR model_map_gic(ULONG index, APTR address);
APTR model_map_rp1(APTR address);
APTR model_map_mip(APTR address);
void model_write32(ULONG value, volatile void *address);
APTR model_map_timer(void);
void model_reset(void);
void model_clock_set(BOOL present, ULONG now);
ULONG model_gic_address(ULONG index);
ULONG model_rp1_address(ULONG rp1);
ULONG model_rp1_count(void);
ULONG model_mip_address(ULONG mip);
ULONG model_mip_count(void);
ULONG model_read(const UBYTE *page, ULONG offset);
void model_poke(UBYTE *page, ULONG offset, ULONG value);
void model_ring(const ULONG *lines, ULONG count);
void model_served(void);
APTR model_map_armctrl(ULONG block, APTR address);
ULONG model_armctrl_address(ULONG block);
ULONG model_armctrl_register(ULONG block, ULONG offset);
void model_armctrl_preset(ULONG block, ULONG offset, ULONG value);
void model_armctrl_first_number(ULONG first);
void model_armctrl_ring(const ULONG *lines, ULONG count);
void model_armctrl_served(ULONG number, BOOL claimed);
BOOL model_armctrl_enabled(ULONG line);
BOOL model_armctrl_pending(ULONG line);

/* loader.c: modules, and exec's calls for them */
void loader_install(void);
void loader_missing(const char *name);
void loader_fail_after(ULONG count); /* one allocation fails after this many */
void loader_old_gic400(void);
BOOL loader_second_copy(const char *name);
struct Library *loader_open(const char *name, ULONG version);
struct Library *loader_base(const char *name);
struct Interrupt *loader_exter(void);
ULONG loader_held(void);
ULONG loader_disables(void); /* the calls of Disable() since the last call of this */
ULONG loader_call(struct Interrupt *server, ULONG number, struct ExecBase *sysBase);
void loader_no_keyboard(void);
BOOL loader_reset_handler(void);
BOOL loader_cold_reboot(void);

/* peekgic.c, peekrp1.c, peekarmctrl.c: what the modules keep */
struct InterruptController;
struct Interrupt *peek_gic_target(ULONG line);
ULONG peek_gic_guard(ULONG line);
BOOL peek_rp1_glue(const struct InterruptController *controller, const struct Interrupt *interrupt);
struct Interrupt *peek_armctrl_target(ULONG line);
ULONG peek_armctrl_guard(ULONG line);
ULONG peek_armctrl_let_through(ULONG bank);

/* legacy.c: a driver that knows gic400.library alone */
BOOL legacy_stubs_forward(const struct Library *forwarder, char *detail);
LONG legacy_call(struct Library *base, const char *name, ULONG first, ULONG second, struct Interrupt *server,
				 char *detail);

#endif /* INTERRUPT_LOGIC_MODEL_H */
