@echo off
rem Builds PZBoxPlugin.dll next to this file with the C# compiler that ships
rem with Windows (.NET Framework 4.x). No Visual Studio or .NET SDK needed.
rem
rem   build_plugin.bat                       uses the newest ETABS found
rem   build_plugin.bat "D:\ETABS 22"         uses that ETABS folder
setlocal

set "CSC=%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
set "NETSTD=%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\netstandard.dll"
if not exist "%CSC%" (
    echo The .NET Framework 4.x compiler was not found: %CSC%
    exit /b 1
)

set "ETABS_DIR=%~1"
if "%ETABS_DIR%"=="" (
    for /d %%D in ("%ProgramFiles%\Computers and Structures\ETABS *") do set "ETABS_DIR=%%~fD"
)
if not exist "%ETABS_DIR%\ETABSv1.dll" (
    echo ETABSv1.dll was not found. Give the ETABS folder:  build_plugin.bat "C:\Program Files\Computers and Structures\ETABS 22"
    exit /b 1
)

set "REFS=/r:"%ETABS_DIR%\ETABSv1.dll" /r:System.Windows.Forms.dll"
if exist "%NETSTD%" set "REFS=%REFS% /r:"%NETSTD%""

echo Building with %ETABS_DIR%\ETABSv1.dll
"%CSC%" /nologo /target:library /platform:anycpu /optimize+ /out:"%~dp0PZBoxPlugin.dll" %REFS% "%~dp0PZBoxPlugin.cs"
if errorlevel 1 exit /b 1
echo Built %~dp0PZBoxPlugin.dll
echo Do not copy ETABSv1.dll next to it: ETABS uses its own.
