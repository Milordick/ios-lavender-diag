/*
 * In the shared cache calls go straight to a function, not through a pointer: neither dyld's interposing nor changed pointers reach
 * them. The function's first four instructions become a jump to ours, in this process's own copy of the page.
 */
#include <libkern/OSCacheControl.h>
#include <mach/mach.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

__attribute__((unused)) static kern_return_t
hook(const void *old, const void *new)
{
	const struct { uint32_t ldr, br; uint64_t to; } __attribute__((packed)) jump = { 0x58000050, 0xd61f0200, (uint64_t)new };  /* ldr x16, 8; br x16 */
	const vm_address_t a = (vm_address_t)old, page = a & ~(vm_address_t)(vm_page_size - 1);
	const vm_size_t size = ((a + sizeof(jump) - 1) & ~(vm_address_t)(vm_page_size - 1)) + vm_page_size - page;
	kern_return_t e = vm_protect(mach_task_self(), page, size, 0, VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY);
	if (e == 0) {
		memcpy((void *)a, &jump, sizeof(jump));
		e = vm_protect(mach_task_self(), page, size, 0, VM_PROT_READ | VM_PROT_EXECUTE);
		sys_icache_invalidate((void *)a, sizeof(jump));
	}
	return e;
}

/* a program's messages: into LOG if that file is there (its user may not make one), else to the error output */
#include <stdarg.h>
#include <stdio.h>
#include <time.h>
#ifdef LOG
__attribute__((format(printf, 1, 2), unused)) static void
note(const char *f, ...)
{
	static FILE *log;
	va_list a;
	if (log == NULL) {
		log = fopen(LOG, "r+");
		log = log == NULL ? stderr : log;
		(void)ftruncate(fileno(log), 0);
	}
	flockfile(log);
	fprintf(log, "%10.3f ", clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1e9);
	va_start(a, f);
	vfprintf(log, f, a);
	va_end(a);
	fflush(log);
	funlockfile(log);
}
#endif
