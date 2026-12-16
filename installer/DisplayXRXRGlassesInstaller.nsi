; DisplayXR Glasses Plug-in Installer
; Copyright 2026, The DisplayXR Project
; SPDX-License-Identifier: Apache-2.0
;
; Registers the plug-in at HKLM\Software\DisplayXR\DisplayProcessors\xr-glasses
; so the runtime's registry-driven discovery (target_plugin_loader.c) picks it up
; at xrCreateInstance time. Mirrors the discovery contract in
; docs/specs/runtime/plugin-discovery.md (runtime repo).
;
; It also allowlists the DLL's SHA-256 under
; HKLM\Software\DisplayXR\Trust\Allowlist (ADR-054 N4b) — the plug-in is not
; Authenticode-signed yet, and the Windows loader refuses an unsigned DLL that
; is not allowlisted. See the "provenance allowlist" block below.

;--------------------------------
; Build-time definitions (passed from CMake):
;   VERSION, VERSION_MAJOR, VERSION_MINOR, VERSION_PATCH, BUILD_NUM
;   BIN_DIR    — <prefix>/bin (the DLL lives in BIN_DIR\plugins\)
;   SOURCE_DIR — repo root (for the license file)
;   OUTPUT_DIR — where the Setup .exe is written

!ifndef VERSION
	!define VERSION "0.1.0"
!endif
!ifndef VERSION_MAJOR
	!define VERSION_MAJOR "0"
!endif
!ifndef VERSION_MINOR
	!define VERSION_MINOR "1"
!endif
!ifndef VERSION_PATCH
	!define VERSION_PATCH "0"
!endif
!ifndef BUILD_NUM
	!define BUILD_NUM "0"
!endif

;--------------------------------
; Code signing (SIGN_CMD passed from CMake; empty = unsigned build).
!ifdef SIGN_CMD
	!if "${SIGN_CMD}" != ""
		!finalize '${SIGN_CMD} "%1"'
		!uninstfinalize '${SIGN_CMD} "%1"'
	!endif
!endif

;--------------------------------
; General attributes

Name "DisplayXR Glasses Plug-in ${VERSION}"
OutFile "${OUTPUT_DIR}\DisplayXRXRGlassesSetup-${VERSION}.${BUILD_NUM}.exe"
InstallDir "$PROGRAMFILES64\DisplayXR\Plugins\XRGlasses"
InstallDirRegKey HKLM "Software\DisplayXR\Plugins\XRGlasses" "InstallPath"
RequestExecutionLevel admin
ShowInstDetails show
ShowUninstDetails show
; A silent install must never skip a locked file and exit 0.
AllowSkipFiles off

!include "MUI2.nsh"
!include "FileFunc.nsh"
!include "x64.nsh"
!include "LogicLib.nsh"

;--------------------------------
; ADR-054 N4b provenance allowlist.
;
; The runtime's loader refuses an unsigned plug-in unless its SHA-256 is under
; HKLM\Software\DisplayXR\Trust\Allowlist. installer/gen_allowlist_nsh.cmake
; computes the row for the exact DLL being packed (ALLOWLIST_NSH is passed by
; installer/CMakeLists.txt); the macros write it at install and drop it at
; uninstall. A hand-run makensis without the define builds an installer that
; writes no row (a signed release needs none). Mirrors the runtime installer.
!ifdef ALLOWLIST_NSH
	!include "${ALLOWLIST_NSH}"
!else
	!macro DXR_ALLOWLIST_WRITE
	!macroend
	!macro DXR_ALLOWLIST_REMOVE
	!macroend
!endif

; Rows would otherwise accumulate across in-place upgrades (each build writes
; the digest of the DLL IT ships; the uninstaller only knows its own). So before
; writing, and again at uninstall, delete every Allowlist value whose DATA
; carries THIS installer's note "(DisplayXR Glasses installer " — the text
; gen_allowlist_nsh.cmake writes — or the legacy note "(DisplayXR XR Glasses
; installer " that builds before the rename wrote, so upgrading from one of
; those still removes its row. Rows any other installer, the dev scripts or
; CI wrote carry other notes and are never touched. NSIS has no regex: scan the
; data with a case-sensitive fixed-width window. Ported from the runtime's
; DXR_ALLOWLIST_PURGE_OWN_FN; runs in the caller's (64-bit) registry view.
!define DXR_ALLOWLIST_KEY "Software\DisplayXR\Trust\Allowlist"
!define DXR_GLASSES_ALLOWLIST_OWN_NOTE "(DisplayXR Glasses installer "
!define DXR_GLASSES_ALLOWLIST_LEGACY_NOTE "(DisplayXR XR Glasses installer "
!macro DXR_GLASSES_ALLOWLIST_PURGE_OWN_FN PREFIX
Function ${PREFIX}DxrGlassesAllowlistPurgeOwnRows
	Push $0 ; value index
	Push $1 ; value name
	Push $2 ; value data
	Push $3 ; note length
	Push $4 ; data length
	Push $5 ; scan position
	Push $6 ; scan window / end
	Push $7 ; legacy note length
	StrLen $3 "${DXR_GLASSES_ALLOWLIST_OWN_NOTE}"
	StrLen $7 "${DXR_GLASSES_ALLOWLIST_LEGACY_NOTE}"
	StrCpy $0 0
next_value:
	ClearErrors
	EnumRegValue $1 HKLM "${DXR_ALLOWLIST_KEY}" $0
	IfErrors purge_done
	StrCmp $1 "" purge_done
	ClearErrors
	ReadRegStr $2 HKLM "${DXR_ALLOWLIST_KEY}" $1
	IfErrors keep_value ; not a string: not one of ours
	StrLen $4 $2
	StrCpy $5 0
scan:
	IntOp $6 $5 + $3
	IntCmp $6 $4 0 0 keep_value ; window would run past the end
	StrCpy $6 $2 $3 $5
	StrCmpS $6 "${DXR_GLASSES_ALLOWLIST_OWN_NOTE}" own_value
	IntOp $6 $5 + $7
	IntCmp $6 $4 0 0 next_pos ; the longer legacy note would run past the end
	StrCpy $6 $2 $7 $5
	StrCmpS $6 "${DXR_GLASSES_ALLOWLIST_LEGACY_NOTE}" own_value
next_pos:
	IntOp $5 $5 + 1
	Goto scan
own_value:
	DetailPrint "Allowlist: removing previous DisplayXR Glasses installer row $1 ($2)"
	DeleteRegValue HKLM "${DXR_ALLOWLIST_KEY}" $1
	Goto next_value ; the same index now names the next value
keep_value:
	IntOp $0 $0 + 1
	Goto next_value
purge_done:
	Pop $7
	Pop $6
	Pop $5
	Pop $4
	Pop $3
	Pop $2
	Pop $1
	Pop $0
FunctionEnd
!macroend
!insertmacro DXR_GLASSES_ALLOWLIST_PURGE_OWN_FN ""
!insertmacro DXR_GLASSES_ALLOWLIST_PURGE_OWN_FN "un."

!define MUI_ABORTWARNING

;--------------------------------
; Pages

!insertmacro MUI_PAGE_WELCOME
!insertmacro MUI_PAGE_LICENSE "${SOURCE_DIR}\LICENSE"
!insertmacro MUI_PAGE_DIRECTORY
!insertmacro MUI_PAGE_INSTFILES
!insertmacro MUI_PAGE_FINISH

!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES

!insertmacro MUI_LANGUAGE "English"

;--------------------------------
; Installer section

Section "DisplayXR Glasses Plug-in" SecPlugin
	SectionIn RO

	; NSIS is 32-bit; force the 64-bit registry view to match the runtime.
	SetRegView 64

	; ---------------------------------------------------------------
	; Hard prereq: the DisplayXR runtime must already be installed.
	; Without it, DisplayXR-XRGlasses.dll's DisplayXRClient.dll
	; import can't resolve and LoadLibraryEx fails.
	; ---------------------------------------------------------------
	ReadRegStr $0 HKLM "Software\DisplayXR\Runtime" "InstallPath"
	${If} $0 == ""
		MessageBox MB_OK|MB_ICONSTOP \
			"DisplayXR Runtime is required and was not found.$\r$\n$\r$\nInstall it first from https://github.com/DisplayXR/displayxr-runtime/releases then retry."
		Abort
	${EndIf}
	${IfNot} ${FileExists} "$0\DisplayXRClient.dll"
		MessageBox MB_OK|MB_ICONSTOP \
			"DisplayXR Runtime path registered ($0) but DisplayXRClient.dll is missing. Reinstall the runtime then retry."
		Abort
	${EndIf}
	DetailPrint "Verified DisplayXR Runtime at $0"

	SetOutPath "$INSTDIR"

	; Stop the service before overwriting the DLL (it maps plug-in DLLs once a
	; client connects). Restarted at the end of the section.
	nsExec::ExecToLog 'taskkill /f /im displayxr-service.exe'
	Pop $0
	Sleep 1500

	; Install the plug-in DLL.
	File "${BIN_DIR}\plugins\DisplayXR-XRGlasses.dll"

	; Allowlist exactly these bytes (ADR-054 N4b) before registering, so the
	; loader admits the DLL as soon as it is discoverable. Drop any row a
	; previous version of this installer wrote first.
	Call DxrGlassesAllowlistPurgeOwnRows
	!insertmacro DXR_ALLOWLIST_WRITE

	; ---------------------------------------------------------------
	; Register at HKLM\Software\DisplayXR\DisplayProcessors\xr-glasses.
	;
	; ProbeOrder=50 — the hardware band (1-99): probe() declines cleanly when
	; no glasses are present, so sim-display still wins on other machines.
	; ---------------------------------------------------------------
	WriteRegStr   HKLM "Software\DisplayXR\DisplayProcessors\xr-glasses" \
		"Binary"          "$INSTDIR\DisplayXR-XRGlasses.dll"
	WriteRegStr   HKLM "Software\DisplayXR\DisplayProcessors\xr-glasses" \
		"DisplayName"     "DisplayXR Glasses"
	WriteRegStr   HKLM "Software\DisplayXR\DisplayProcessors\xr-glasses" \
		"Vendor"          "The DisplayXR Project"
	WriteRegStr   HKLM "Software\DisplayXR\DisplayProcessors\xr-glasses" \
		"Version"         "${VERSION}"
	WriteRegStr   HKLM "Software\DisplayXR\DisplayProcessors\xr-glasses" \
		"UninstallString" "$\"$INSTDIR\Uninstall.exe$\""
	WriteRegDWORD HKLM "Software\DisplayXR\DisplayProcessors\xr-glasses" \
		"ProbeOrder"      50

	; Track our own install location.
	WriteRegStr HKLM "Software\DisplayXR\Plugins\XRGlasses" "InstallPath" "$INSTDIR"
	WriteRegStr HKLM "Software\DisplayXR\Plugins\XRGlasses" "Version"     "${VERSION}"

	WriteUninstaller "$INSTDIR\Uninstall.exe"

	; Add/Remove Programs entry.
	WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\DisplayXRXRGlasses" \
		"DisplayName" "DisplayXR Glasses Plug-in"
	WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\DisplayXRXRGlasses" \
		"UninstallString" "$\"$INSTDIR\Uninstall.exe$\""
	WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\DisplayXRXRGlasses" \
		"QuietUninstallString" "$\"$INSTDIR\Uninstall.exe$\" /S"
	WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\DisplayXRXRGlasses" \
		"Publisher" "The DisplayXR Project"
	WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\DisplayXRXRGlasses" \
		"DisplayVersion" "${VERSION}"
	WriteRegDWORD HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\DisplayXRXRGlasses" \
		"NoModify" 1
	WriteRegDWORD HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\DisplayXRXRGlasses" \
		"NoRepair" 1

	; Restart the service unless the bundle passed /NOSTART.
	${GetParameters} $R0
	ClearErrors
	${GetOptions} $R0 "/NOSTART" $R1
	${IfNot} ${Errors}
		DetailPrint "Skipping service restart (/NOSTART)."
	${Else}
		ReadRegStr $0 HKLM "Software\DisplayXR\Runtime" "InstallPath"
		${If} $0 != ""
		${AndIf} ${FileExists} "$0\displayxr-service.exe"
			DetailPrint "Restarting DisplayXR Service..."
			; Exec starts the child in the current output directory. Left at
			; $INSTDIR, the long-lived service would hold the plug-in folder as
			; its working directory and no uninstall could remove it.
			SetOutPath "$0"
			Exec '"$0\displayxr-service.exe"'
		${EndIf}
	${EndIf}
SectionEnd

;--------------------------------
; Uninstaller

Section "Uninstall"
	SetRegView 64

	; Drop the discovery key first so the runtime doesn't pick us up after the
	; DLL is gone.
	DeleteRegKey HKLM "Software\DisplayXR\DisplayProcessors\xr-glasses"

	; Remove our allowlist row(s): this build's digest, plus any row an older
	; version of this installer left behind. Empty Trust keys go too.
	Call un.DxrGlassesAllowlistPurgeOwnRows
	!insertmacro DXR_ALLOWLIST_REMOVE

	; Release the DLL before deleting it. The service maps plug-in DLLs once a
	; client connects, and a plain Delete of a mapped DLL fails SILENTLY — the
	; trap the Leia plug-in's uninstaller documents. Stop the service (as the
	; installer does), and restart it at the end if it was running; it comes
	; back without us, since the discovery key is already gone. An in-process
	; app could still hold the DLL: /REBOOTOK then schedules the delete instead
	; of leaving the file behind unnoticed.
	nsExec::ExecToLog 'taskkill /f /im displayxr-service.exe'
	Pop $1 ; 0 = a running service was stopped
	${If} $1 == 0
		Sleep 1500
	${EndIf}

	Delete /REBOOTOK "$INSTDIR\DisplayXR-XRGlasses.dll"
	${If} ${RebootFlag}
		DetailPrint "DisplayXR-XRGlasses.dll is in use; it will be removed at the next restart."
	${EndIf}
	Delete "$INSTDIR\Uninstall.exe"
	; Step out of $INSTDIR first: a directory that is any process's working
	; directory (including ours) cannot be removed.
	SetOutPath "$TEMP"
	RMDir "$INSTDIR"
	RMDir "$PROGRAMFILES64\DisplayXR\Plugins"

	DeleteRegKey HKLM "Software\DisplayXR\Plugins\XRGlasses"
	DeleteRegKey HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\DisplayXRXRGlasses"
	DeleteRegKey /ifempty HKLM "Software\DisplayXR\Plugins"

	; Bring the service back if we stopped it.
	${If} $1 == 0
		ReadRegStr $0 HKLM "Software\DisplayXR\Runtime" "InstallPath"
		${If} $0 != ""
		${AndIf} ${FileExists} "$0\displayxr-service.exe"
			DetailPrint "Restarting DisplayXR Service..."
			; Exec starts the child in the current output directory. Left at
			; $INSTDIR, the long-lived service would hold the plug-in folder as
			; its working directory and no uninstall could remove it.
			SetOutPath "$0"
			Exec '"$0\displayxr-service.exe"'
		${EndIf}
	${EndIf}
SectionEnd

;--------------------------------
; (No section descriptions: there is no components page to show them on —
; the template's MUI_FUNCTION_DESCRIPTION block only produced warning 6000s.)

;--------------------------------
; Installer functions

Function .onInit
	${IfNot} ${RunningX64}
		MessageBox MB_ICONSTOP "This plug-in requires 64-bit Windows."
		Abort
	${EndIf}
FunctionEnd

;--------------------------------
; Version information

VIProductVersion "${VERSION_MAJOR}.${VERSION_MINOR}.${VERSION_PATCH}.0"
VIAddVersionKey "ProductName" "DisplayXR Glasses Plug-in"
VIAddVersionKey "CompanyName" "The DisplayXR Project"
VIAddVersionKey "LegalCopyright" "Copyright (c) 2026 The DisplayXR Project"
VIAddVersionKey "FileDescription" "DisplayXR Glasses Display Processor Plug-in Installer"
VIAddVersionKey "FileVersion" "${VERSION}"
VIAddVersionKey "ProductVersion" "${VERSION}"
