@echo off
setlocal
rem Builds both EXEs of the integrated rig: all parts, one window, one Mega.
rem The final build goes to bin\Demos, the synthetic test build to
rem bin\Demos\placeholder.

set "ROOT=%~dp0"
set "MSBUILD=C:\Program Files\Microsoft Visual Studio\18\Community\MSBuild\Current\Bin\MSBuild.exe"

if not exist "%MSBUILD%" (
    echo MSBuild not found at:
    echo   %MSBUILD%
    echo Edit this file and point MSBUILD at your Visual Studio installation.
    exit /b 1
)

"%MSBUILD%" "%ROOT%KinectRig.sln" /p:Configuration=Debug /m /nologo /v:minimal
if errorlevel 1 exit /b %errorlevel%

echo.
echo Built:
echo   %ROOT%bin\Demos\KinectRig.exe
echo   %ROOT%bin\Demos\placeholder\KinectRigPlaceholder.exe
