#!/usr/bin/env bash
# 캘리브 결과(로봇이 "만드는" 파일)를 두는 폴더 규칙 — 데이터 폴더 규칙(SW1-1959, 2026-12-17 사용자 결정 C:
# edieOS 서비스 계정이 root → edie 로 바뀌어 실행 계정으로는 구분할 수 없다).
#   EDIE_CALIB_DIR 가 비어 있지 않으면 그대로(최우선).
#   없으면: EDIE_DATA_ROOT 가 있으면 절대 경로면 <EDIE_DATA_ROOT>/calib(아니면 정할 수 없음),
#           os 이름 = edieOS 면 /var/lib/edie 가 마운트 지점일 때만 <system_root>/data/calib
#             (아니면 정할 수 없음 — 홈으로 물러서지 않고 system_root 를 만들지 않는다),
#           그 밖(Ubuntu·빈 이름·모르는 이름)은 $HOME/.edie/calib(HOME 비면 정할 수 없음).
#   실행 계정(uid)은 보지 않고, 쓰기 권한도 보지 않는다.
#   설치본(/opt/edie/current/share)과는 다른 자리다 — 거기엔 로봇이 "읽는" 설정(캘리브 yaml 등)만 둔다.
# pipeline.sh 가 source 해서 쓰고, test/test_calib_dir.sh 가 인자를 바꿔 가며 시험한다.

# edie_os_name [파일…] — os-release 를 줄 단위로 읽어 NAME= 값을 낸다(셸 실행 금지).
# 파일이 없을 때만 다음 파일을 본다. 있으면 못 읽거나 NAME= 이 없으면 빈 이름으로 끝낸다.
edie_os_name() {
  local files=("$@") f line name
  if [ "${#files[@]}" -eq 0 ]; then
    files=(/etc/os-release /usr/lib/os-release)
  fi
  for f in "${files[@]}"; do
    if [ ! -e "$f" ]; then
      continue
    fi
    if [ ! -r "$f" ]; then
      echo ""
      return 0
    fi
    while IFS= read -r line || [ -n "$line" ]; do
      while [ "${line%$'\r'}" != "$line" ]; do
        line=${line%$'\r'}
      done
      case "$line" in
        NAME=*)
          name=${line#NAME=}
          if [ "${#name}" -ge 2 ] && [ "${name:0:1}" = "${name: -1}" ]; then
            case "${name:0:1}" in
              '"'|"'") name=${name:1:${#name}-2} ;;
            esac
          fi
          printf '%s\n' "$name"
          return 0
          ;;
      esac
    done < "$f"
    echo ""
    return 0
  done
  echo ""
  return 0
}

# edie_is_mountpoint <경로> — Python os.path.ismount 와 같은 답(0 = 마운트, 1 = 아님).
# python3 가 없으면 util-linux mountpoint 로 대신(같은 파일시스템을 bind mount 한 자리는 이쪽만 마운트로 본다),
# 둘 다 없으면 2(확인 불가).
edie_is_mountpoint() {
  if command -v python3 >/dev/null 2>&1; then
    python3 -c 'import os,sys; sys.exit(0 if os.path.ismount(sys.argv[1]) else 1)' "$1"
    return $?
  fi
  if command -v mountpoint >/dev/null 2>&1; then
    mountpoint -q "$1"
    return $?
  fi
  return 2
}

# edie_default_calib_dir [os_name] [system_root] [home] [mounted]  — 인자는 시험용(기본: 실제 값)
#   mounted: 1 = system_root 가 마운트 지점, 0 = 아님(셸 종료 코드와 반대 — 읽기 쉬운 쪽으로)
edie_default_calib_dir() {
  local os_name root home mounted rc mount_why="/var/lib/edie not mounted"
  if [ "$#" -ge 1 ]; then os_name="$1"; else os_name=$(edie_os_name); fi
  root="${2:-/var/lib/edie}"
  if [ "$#" -ge 3 ]; then home="$3"; else home="${HOME:-}"; fi
  if [ "$#" -ge 4 ]; then
    mounted="$4"
  else
    edie_is_mountpoint "$root"; rc=$?
    if [ "$rc" = "0" ]; then
      mounted=1
    else
      mounted=0
      [ "$rc" = "2" ] && mount_why="/var/lib/edie 마운트 확인 불가(python3·mountpoint 없음)"
    fi
  fi
  if [ "$os_name" = "edieOS" ]; then
    if [ "$mounted" = "1" ]; then
      echo "$root/data/calib"
    else
      echo "edie_default_calib_dir: 캘리브 결과 폴더를 정할 수 없다($mount_why) — EDIE_CALIB_DIR 로 직접 지정할 수 있다" >&2
      return 1
    fi
  elif [ -n "$home" ]; then
    echo "$home/.edie/calib"
  else
    echo "edie_default_calib_dir: 캘리브 결과 폴더를 정할 수 없다(HOME empty) — EDIE_CALIB_DIR 로 직접 지정할 수 있다" >&2
    return 1
  fi
}

# edie_resolve_calib_dir [같은 인자] — EDIE_CALIB_DIR → EDIE_DATA_ROOT → 기본 규칙
edie_resolve_calib_dir() {
  if [ -n "${EDIE_CALIB_DIR:-}" ]; then
    echo "$EDIE_CALIB_DIR"
    return 0
  fi
  if [ -n "${EDIE_DATA_ROOT:-}" ]; then
    case "$EDIE_DATA_ROOT" in
      /*)
        echo "$EDIE_DATA_ROOT/calib"
        return 0
        ;;
      *)
        echo "edie_resolve_calib_dir: 캘리브 결과 폴더를 정할 수 없다(EDIE_DATA_ROOT not absolute) — EDIE_CALIB_DIR 로 직접 지정할 수 있다" >&2
        return 1
        ;;
    esac
  fi
  edie_default_calib_dir "$@"
}
