#!/usr/bin/env bash
#
# Gate: the image's mem routines are tinymem's.
#
# The adapter links tinymem (osc-host-ch32's `tinymem` feature), whose
# routines are short assembly loops. compiler_builtins' versions are general
# word routines several times the size. This fails when a compiler_builtins
# mem routine is linked, or a memcpy, memmove, memset, memcmp or bcmp symbol
# is not a strong global (tinymem defines strong symbols, compiler_builtins
# weak ones).
#
# Usage: ci/check-mem.sh [ELF]
#   Run from the repo root; ELF defaults to the release adapter image.
set -euo pipefail

elf="${1:-boards/osc-adapter-wchlinke/target/riscv32imc-unknown-none-elf/release/osc-adapter-wchlinke}"
if [[ ! -f "$elf" ]]; then
  echo "error: ELF not found: $elf" >&2
  exit 2
fi

host="$(rustc -vV | sed -n 's/^host: //p')"
nm="$(rustc --print sysroot)/lib/rustlib/${host}/bin/llvm-nm"
if [[ ! -x "$nm" ]]; then
  echo "error: llvm-nm not found (add the 'llvm-tools' rustup component)" >&2
  exit 2
fi

mem='memcpy|memmove|memset|memcmp|bcmp'

# "<type> <name>" per defined symbol, demangled.
syms="$("$nm" -C --defined-only "$elf" | awk '{ t = $2; $1 = $2 = ""; sub(/^ +/, ""); print t, $0 }')"

builtins="$(awk '{ n = substr($0, 3) } n ~ /^compiler_builtins::mem::/ { print n }' <<<"$syms" | sort -u)"
weak="$(awk -v re="^($mem)\$" '$2 ~ re && $1 != "T" { print $2 " (" $1 ")" }' <<<"$syms")"
if [[ -n "$builtins$weak" ]]; then
  echo "FAIL: $elf links mem routines other than tinymem's:" >&2
  sed '/^$/d; s/^/    /' <<<"$builtins"$'\n'"$weak" >&2
  echo >&2
  echo "Link tinymem and no other mem routine." >&2
  exit 1
fi
echo "OK: tinymem's mem routines only in $elf"
