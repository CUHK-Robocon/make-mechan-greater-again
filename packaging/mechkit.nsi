; MechKit Windows x64 Installer Script (NSIS Modern UI 2)
!include "MUI2.nsh"
!include "x64.nsh"
!include "FileFunc.nsh"

!define APP_NAME "MechKit"
!ifndef APP_VERSION
  !define APP_VERSION "0.0.3"
!endif
!define APP_PUBLISHER "MechKit"
!define APP_DESC "CAD Automation & Fabrication Suite"
!define APP_EXE "MechKit.exe"
!define UNINST_KEY "Software\Microsoft\Windows\CurrentVersion\Uninstall\${APP_NAME}"

!ifndef STAGE_DIR
  !define STAGE_DIR "..\dist\MechKit-${APP_VERSION}-win64"
!endif
!ifndef OUT_FILE
  !define OUT_FILE "..\dist\MechKit-${APP_VERSION}-win64-setup.exe"
!endif

Name "${APP_NAME} ${APP_VERSION}"
OutFile "${OUT_FILE}"
InstallDir "$PROGRAMFILES64\${APP_NAME}"
InstallDirRegKey HKLM "${UNINST_KEY}" "InstallLocation"
RequestExecutionLevel admin
Unicode True

SetCompressor /SOLID lzma

; Modern UI Configuration
!define MUI_ABORTWARNING
!ifdef APP_ICON
  !define MUI_ICON "${APP_ICON}"
  !define MUI_UNICON "${APP_ICON}"
!endif
!define MUI_WELCOMEPAGE_TITLE "Welcome to ${APP_NAME} ${APP_VERSION} Setup"
!define MUI_WELCOMEPAGE_TEXT "This wizard will install ${APP_NAME} ${APP_VERSION} (${APP_DESC}) on your computer.$\r$\n$\r$\nAll required C++, OpenCASCADE, and OpenGL runtime libraries are bundled—no extra dependencies required.$\r$\n$\r$\nClick Next to continue."
!define MUI_FINISHPAGE_RUN "$INSTDIR\${APP_EXE}"
!define MUI_FINISHPAGE_RUN_TEXT "Launch ${APP_NAME} ${APP_VERSION}"

; Installer Pages
!insertmacro MUI_PAGE_WELCOME
!insertmacro MUI_PAGE_DIRECTORY
!insertmacro MUI_PAGE_INSTFILES
!insertmacro MUI_PAGE_FINISH

; Uninstaller Pages
!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES

!insertmacro MUI_LANGUAGE "English"

Var PrevVersion

Function .onInit
  SetRegView 64
  ClearErrors
  ReadRegStr $PrevVersion HKLM "${UNINST_KEY}" "DisplayVersion"
  IfErrors done
  StrCmp $PrevVersion "" done
  MessageBox MB_ICONINFORMATION|MB_OKCANCEL "MechKit $PrevVersion is already installed on this PC.$\r$\n$\r$\nClick OK to upgrade in-place to MechKit ${APP_VERSION}. Your UI preferences will be preserved." IDOK done
  Abort
done:
FunctionEnd

Section "MechKit Core (Required)" SecCore
  SectionIn RO
  SetOutPath "$INSTDIR"

checkRunning:
  IfFileExists "$INSTDIR\${APP_EXE}" 0 cleanStale
  ClearErrors
  FileOpen $0 "$INSTDIR\${APP_EXE}" a
  IfErrors appRunning
  FileClose $0
  Goto cleanStale
appRunning:
  MessageBox MB_ICONEXCLAMATION|MB_RETRYCANCEL "MechKit.exe is currently running.$\r$\nPlease close MechKit and click Retry to upgrade to ${APP_NAME} ${APP_VERSION}." IDRETRY checkRunning
  Abort
cleanStale:
  Delete "$INSTDIR\*.dll"
  Delete "$INSTDIR\${APP_EXE}"
  Delete "$INSTDIR\mechkit_cli.exe"
  Delete "$INSTDIR\tunpo_cli.exe"

  ; Copy all staged executables, bundled runtime DLLs, and docs
  File /r "${STAGE_DIR}\*.*"

  ; Create uninstaller
  WriteUninstaller "$INSTDIR\Uninstall.exe"

  ; Start Menu Shortcuts
  CreateDirectory "$SMPROGRAMS\${APP_NAME}"
  CreateShortcut "$SMPROGRAMS\${APP_NAME}\${APP_NAME}.lnk" "$INSTDIR\${APP_EXE}" "" "$INSTDIR\${APP_EXE}" 0
  CreateShortcut "$SMPROGRAMS\${APP_NAME}\Uninstall ${APP_NAME}.lnk" "$INSTDIR\Uninstall.exe"

  ; Desktop Shortcut
  CreateShortcut "$DESKTOP\${APP_NAME}.lnk" "$INSTDIR\${APP_EXE}" "" "$INSTDIR\${APP_EXE}" 0

  ; Register in Windows Apps & Features / Add or Remove Programs
  SetRegView 64
  WriteRegStr HKLM "${UNINST_KEY}" "DisplayName" "${APP_NAME} ${APP_VERSION}"
  WriteRegStr HKLM "${UNINST_KEY}" "DisplayVersion" "${APP_VERSION}"
  WriteRegStr HKLM "${UNINST_KEY}" "Publisher" "${APP_PUBLISHER}"
  WriteRegStr HKLM "${UNINST_KEY}" "InstallLocation" "$INSTDIR"
  WriteRegStr HKLM "${UNINST_KEY}" "DisplayIcon" "$INSTDIR\${APP_EXE},0"
  WriteRegStr HKLM "${UNINST_KEY}" "UninstallString" "$\"$INSTDIR\Uninstall.exe$\""
  WriteRegStr HKLM "${UNINST_KEY}" "QuietUninstallString" "$\"$INSTDIR\Uninstall.exe$\" /S"
  WriteRegDWORD HKLM "${UNINST_KEY}" "NoModify" 1
  WriteRegDWORD HKLM "${UNINST_KEY}" "NoRepair" 1

  ${GetSize} "$INSTDIR" "/S=0K" $0 $1 $2
  IntFmt $0 "0x%08X" $0
  WriteRegDWORD HKLM "${UNINST_KEY}" "EstimatedSize" "$0"
SectionEnd

Section "Uninstall"
  SetRegView 64

  ; Remove shortcuts
  Delete "$DESKTOP\${APP_NAME}.lnk"
  Delete "$SMPROGRAMS\${APP_NAME}\${APP_NAME}.lnk"
  Delete "$SMPROGRAMS\${APP_NAME}\Uninstall ${APP_NAME}.lnk"
  RMDir "$SMPROGRAMS\${APP_NAME}"

  ; Remove installed files
  RMDir /r "$INSTDIR"

  ; Remove Add/Remove Programs registry entry
  DeleteRegKey HKLM "${UNINST_KEY}"
SectionEnd
