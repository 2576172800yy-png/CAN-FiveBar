#!/bin/sh
# 一键回退：停 v2 → 重新拉起现役 S16 栈（/root/s16b18/start-all.sh）
set -u
PATH=/usr/sbin:/usr/bin:/sbin:/bin
export PATH
V2=/root/s16b18/ui-v2
S1=/var/run/s16ui

echo '== 1/3 停 v2 =='
[ -x "$V2/stop-v2.sh" ] || { echo "ERROR 找不到 $V2/stop-v2.sh"; exit 1; }
sh "$V2/stop-v2.sh"

echo '== 2/3 停掉可能残留的现役 watchdog =='
if [ -r "$S1/watchdog.pid" ]; then
    p=$(cat "$S1/watchdog.pid")
    case "$p" in
        ''|*[!0-9]*) : ;;
        *)
            if [ -r "/proc/$p/cmdline" ] && tr '\000' ' ' < "/proc/$p/cmdline" | grep -F -q "/root/s16b18/watchdog.sh"; then
                kill "$p" 2>/dev/null
                sleep 1
            fi
            ;;
    esac
fi

echo '== 3/3 重起现役栈 =='
/root/s16b18/start-all.sh
rc=$?
echo "rollback rc=$rc"
if [ "$rc" -eq 0 ]; then
    echo '现役栈已恢复（47800 在听 + 界面已起）'
else
    echo "现役栈恢复失败 rc=$rc：看 /root/s16b18/s16r2-start.log 与 s16r2-watchdog.log"
fi
exit "$rc"
