#!/usr/bin/env bash
# 이 프로젝트의 시뮬·자율 스택 프로세스를 전부 종료한다. (학습과 FAST-LIO 단독 실험은 건드리지 않는다)
# ros2 launch 를 강제 종료하면 자식 노드가 남으므로, 실행 전후에 이걸로 정리한다.
# 셸(bash/sh)은 대상에서 뺀다: 명령줄 글자에 패턴이 들어 있을 뿐인 셸까지 죽이지 않기 위해서다.
PAT='sim/run_sim\.py|bringup\.launch\.py|install/seungho/lib/seungho|controller_server|planner_server|behavior_server|bt_navigator|lifecycle_manager|fastlio_mapping'
targets() {
  for pid in $(pgrep -f "$PAT"); do
    case "$(cat /proc/$pid/comm 2>/dev/null)" in bash|sh|timeout|setsid|pgrep|"") ;; *) echo $pid ;; esac
  done
}
t=$(targets); [ -n "$t" ] && kill -TERM $t 2>/dev/null && sleep 3
t=$(targets); [ -n "$t" ] && kill -KILL $t 2>/dev/null && sleep 1
echo "남은 프로세스: $(targets | wc -l)"
