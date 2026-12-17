#!/usr/bin/env bash
# lib/calib_dir.sh 규칙 시험 — 실제 /var/lib/edie 대신 임시 폴더, os 이름·마운트 여부는 인자로 흉내낸다.
set -u
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=../lib/calib_dir.sh
. "$here/../lib/calib_dir.sh"
tmp=$(mktemp -d); trap 'chmod -R u+w "$tmp" 2>/dev/null; rm -rf "$tmp"' EXIT
fail=0
check() { if [ "$2" = "$3" ]; then echo "ok   $1"; else echo "FAIL $1: got '$2' want '$3'"; fail=1; fi; }

unset EDIE_CALIB_DIR EDIE_DATA_ROOT

# 1) os 이름별 기본 규칙 (인자: os_name system_root home mounted; mounted 1=마운트, 0=아님)
check "Ubuntu → \$HOME/.edie/calib" "$(edie_default_calib_dir Ubuntu "$tmp/sys" "$tmp/home" 1)" "$tmp/home/.edie/calib"
[ -e "$tmp/sys" ] && { echo "FAIL Ubuntu 인데 시스템 폴더를 만들었다"; fail=1; }

check "edieOS + 마운트 → <system_root>/data/calib" "$(edie_default_calib_dir edieOS "$tmp/sys" "$tmp/home" 1)" "$tmp/sys/data/calib"
[ -e "$tmp/sys" ] && { echo "FAIL edieOS 마운트인데 system_root 를 만들었다"; fail=1; }

why=$(edie_default_calib_dir edieOS "$tmp/nosys" "$tmp/home" 0 2>&1); rc=$?
check "edieOS + 마운트 아님(없음) → 정할 수 없음" "$rc" "1"
case "$why" in *"/var/lib/edie not mounted"*) echo "ok   사유에 /var/lib/edie not mounted";; *) echo "FAIL 사유: $why"; fail=1;; esac
[ -e "$tmp/nosys" ] && { echo "FAIL 마운트 아닌데 system_root 를 만들었다"; fail=1; }

mkdir -p "$tmp/sys_exists"
if edie_default_calib_dir edieOS "$tmp/sys_exists" "$tmp/home" 0 >/dev/null 2>&1; then
  echo "FAIL edieOS 마운트 아님(있음)인데 성공"; fail=1
else
  echo "ok   edieOS + 마운트 아님(있음) → 정할 수 없음"
fi

for name in Debian ""; do
  check "모르는 os 이름 '$name' → 홈" "$(edie_default_calib_dir "$name" "$tmp/sys_exists" "$tmp/home" 1)" "$tmp/home/.edie/calib"
done

if out=$(edie_default_calib_dir Ubuntu "$tmp/sys" "" 1 2>/dev/null); then
  echo "FAIL HOME 없음인데 성공('$out')"; fail=1
else
  echo "ok   HOME 비면 → 정할 수 없음(실패 반환)"
fi

# 2) 환경변수 우선순위
check "EDIE_CALIB_DIR 우선" "$(EDIE_CALIB_DIR="$tmp/custom" edie_resolve_calib_dir Ubuntu "$tmp/sys" "$tmp/home" 1)" "$tmp/custom"
check "EDIE_DATA_ROOT 절대 → <root>/calib" "$(EDIE_DATA_ROOT="$tmp/data" edie_resolve_calib_dir Ubuntu "$tmp/sys" "$tmp/home" 1)" "$tmp/data/calib"
if out=$(EDIE_DATA_ROOT="rel/data" edie_resolve_calib_dir Ubuntu "$tmp/sys" "$tmp/home" 1 2>/dev/null); then
  echo "FAIL EDIE_DATA_ROOT 상대인데 성공('$out')"; fail=1
else
  echo "ok   EDIE_DATA_ROOT 상대 → 정할 수 없음(실패 반환)"
fi
check "환경변수 없으면 기본 규칙" "$(edie_resolve_calib_dir Ubuntu "$tmp/sys" "$tmp/home" 1)" "$tmp/home/.edie/calib"
check "EDIE_CALIB_DIR 이 EDIE_DATA_ROOT 보다 우선" "$(EDIE_CALIB_DIR="$tmp/c" EDIE_DATA_ROOT="$tmp/d" edie_resolve_calib_dir Ubuntu "$tmp/sys" "$tmp/home" 1)" "$tmp/c"

# 3) edie_os_name 파서
printf 'NAME="edieOS"\n' > "$tmp/os1"
check "os-release 큰따옴표" "$(edie_os_name "$tmp/os1")" "edieOS"
printf "NAME='Ubuntu'\n" > "$tmp/os2"
check "os-release 작은따옴표" "$(edie_os_name "$tmp/os2")" "Ubuntu"
printf 'NAME=Debian\r\n' > "$tmp/os3"
check "os-release CRLF" "$(edie_os_name "$tmp/os3")" "Debian"
printf 'ID=edie\nPRETTY_NAME="edieOS 1.0"\n' > "$tmp/os4"
check "PRETTY_NAME 만 있으면 빈 이름" "$(edie_os_name "$tmp/os4")" ""
printf 'NAME="edieOS"\n' > "$tmp/os5"
check "첫 파일 없음 → 둘째 파일" "$(edie_os_name "$tmp/no_such" "$tmp/os5")" "edieOS"
check "있는데 NAME 없음 → 다음 파일 안 봄" "$(edie_os_name "$tmp/os4" "$tmp/os5")" ""

# 4) 마운트 확인
# 넷째 인자를 비우면 실제 마운트 확인을 쓴다 — "/" 는 마운트 지점이라 <"/">/data/calib, 임시 폴더는 아니라 실패(0/1 뜻이 뒤집히면 여기서 잡힌다)
check "인자 없이 실제 확인: edieOS + / → //data/calib" "$(edie_default_calib_dir edieOS / "$tmp/home")" "//data/calib"
if edie_default_calib_dir edieOS "$tmp" "$tmp/home" >/dev/null 2>&1; then echo "FAIL 인자 없이 실제 확인: 임시 폴더가 마운트로"; fail=1; else echo "ok   인자 없이 실제 확인: 임시 폴더 → 정할 수 없음"; fi
if edie_is_mountpoint /; then echo "ok   edie_is_mountpoint / = 마운트"; else echo "FAIL / 가 마운트 아님"; fail=1; fi
if edie_is_mountpoint "$tmp"; then echo "FAIL 임시 폴더가 마운트로 나옴"; fail=1; else echo "ok   edie_is_mountpoint 임시 폴더 = 아님"; fi
# 5) 마운트 확인 도구가 하나도 없으면 "확인 불가" 사유로 멈춘다(마운트 아님으로 잘못 알리지 않게)
why=$(PATH=/nonexistent edie_default_calib_dir edieOS / "$tmp/home" 2>&1); rc=$?
check "python3·mountpoint 없음 → 정할 수 없음" "$rc" "1"
case "$why" in *"확인 불가"*) echo "ok   사유에 확인 불가";; *) echo "FAIL 사유: $why"; fail=1;; esac
exit $fail
