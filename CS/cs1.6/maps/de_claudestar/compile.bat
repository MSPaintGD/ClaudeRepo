@echo off
REM Put sdHLCSG/sdHLBSP/sdHLVIS/sdHLRAD (or ZHLT/VHLT) next to this file
hlcsg -wadinclude claude_star.wad de_claudestar
hlbsp de_claudestar
hlvis -full de_claudestar
hlrad -extra de_claudestar
pause
