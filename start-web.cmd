@echo off
cd /d "%~dp0"
where npm >nul 2>nul
if errorlevel 1 (
  echo Node.js / npm is required.
  pause
  exit /b 1
)
echo Open http://127.0.0.1:5173/ after Vite starts.
call npm run dev
pause
