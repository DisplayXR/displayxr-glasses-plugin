// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Dev-only crash locator (DEBUG_CRASH=1): a first-chance vectored
 *         exception handler that logs the faulting module + offset, so a crash
 *         inside a host app can be mapped back to source with the linker map /
 *         PDB without a debugger attached. Never changes behaviour: it always
 *         returns EXCEPTION_CONTINUE_SEARCH.
 */

#if defined(_WIN32)

#include "glasses_interface.h"

#include "util/u_logging.h"

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <psapi.h>

static LONG CALLBACK
glasses_veh(PEXCEPTION_POINTERS ep)
{
	DWORD code = ep->ExceptionRecord->ExceptionCode;
	// Only hard faults; ignore C++ throws, debug prints, etc.
	if (code != EXCEPTION_ACCESS_VIOLATION && code != EXCEPTION_ILLEGAL_INSTRUCTION &&
	    code != EXCEPTION_INT_DIVIDE_BY_ZERO && code != EXCEPTION_STACK_OVERFLOW &&
	    code != EXCEPTION_PRIV_INSTRUCTION) {
		return EXCEPTION_CONTINUE_SEARCH;
	}

	void *addr = ep->ExceptionRecord->ExceptionAddress;
	HMODULE mod = NULL;
	char name[MAX_PATH] = "?";
	if (GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
	                       (LPCSTR)addr, &mod)) {
		GetModuleFileNameA(mod, name, sizeof(name));
	}
	ULONG_PTR info0 = ep->ExceptionRecord->NumberParameters > 0 ? ep->ExceptionRecord->ExceptionInformation[0] : 0;
	ULONG_PTR info1 = ep->ExceptionRecord->NumberParameters > 1 ? ep->ExceptionRecord->ExceptionInformation[1] : 0;
	U_LOG_E("glasses DEBUG_CRASH: exception 0x%08lx at %s+0x%llx (rw=%llu addr=0x%llx) thread %lu", code, name,
	        (unsigned long long)((ULONG_PTR)addr - (ULONG_PTR)mod), (unsigned long long)info0,
	        (unsigned long long)info1, GetCurrentThreadId());

	// Return addresses on the stack that land in a loaded module: a poor man's backtrace.
	ULONG_PTR *sp = (ULONG_PTR *)ep->ContextRecord->Rsp;
	int shown = 0;
	for (int i = 0; i < 512 && shown < 12; i++) {
		ULONG_PTR v = 0;
		__try {
			v = sp[i];
		} __except (EXCEPTION_EXECUTE_HANDLER) {
			break;
		}
		HMODULE m = NULL;
		if (v > 0x10000 && GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
		                                          GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
		                                      (LPCSTR)v, &m)) {
			char mn[MAX_PATH] = "?";
			GetModuleFileNameA(m, mn, sizeof(mn));
			const char *base = strrchr(mn, '\\');
			U_LOG_E("glasses DEBUG_CRASH:   [sp+%d] %s+0x%llx", i * 8, base ? base + 1 : mn,
			        (unsigned long long)(v - (ULONG_PTR)m));
			shown++;
		}
	}
	return EXCEPTION_CONTINUE_SEARCH;
}

void
glasses_debug_install_crash_handler(void)
{
	static bool installed = false;
	if (!installed) {
		AddVectoredExceptionHandler(1, glasses_veh);
		installed = true;
		U_LOG_W("glasses: DEBUG_CRASH handler installed");
	}
}

#endif
