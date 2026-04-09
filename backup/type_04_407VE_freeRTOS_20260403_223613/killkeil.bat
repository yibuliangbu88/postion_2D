@echo off
echo === start ===

:: 只删编译输出，不删 .opt .uvoptx .uvprojx .uvguix.*
for /r %%i in (
    *.bak,*.ddk,*.edk,*.lst,*.lnp,*.mpf,*.mpj,*.obj,*.omf,*.plg,*.rpt,*.tmp,
    *.__i,*.crf,*.o,*.d,*.axf,*.tra,*.dep,*.iex,*.htm,*.sct,*.map,JLinkLog.txt
) do (
    if exist "%%i" (
        echo del "%%i"
        del "%%i"
    )
)

echo === over ===
pause