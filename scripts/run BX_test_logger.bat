@echo off
set SCRIPT_PATH=%~dp0BX_test_logger.py
python "%SCRIPT_PATH%" --session full_mesh --overwrite
REM python "%SCRIPT_PATH%" --session full_mesh --overwrite --plot
REM python "%SCRIPT_PATH%" --session full_mesh --overwrite --log-format verbose
REM python "%SCRIPT_PATH%" --session test_03_100_cm --overwrite --log-format verbose
REM python "%SCRIPT_PATH%" --session test_03_200_cm --overwrite --log-format verbose
REM python "%SCRIPT_PATH%" --session test_03_300_cm --overwrite --log-format verbose
REM python "%SCRIPT_PATH%" --session test_03_400_cm --overwrite --log-format verbose
REM python "%SCRIPT_PATH%" --session test_03_500_cm --overwrite --log-format verbose
REM python "%SCRIPT_PATH%" --session test_04_814_cm --overwrite --log-format verbose
pause
