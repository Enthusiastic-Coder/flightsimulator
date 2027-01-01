@echo off
python -B "%~dp0storage.py" %*
exit /b %errorlevel%
