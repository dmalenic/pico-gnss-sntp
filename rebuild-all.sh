#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
#

_rebuild_all_prompt_required() {
  local variable_name=$1 prompt=$2 label=$3 silent=${4:-false} value

  while :; do
    if [[ -v $variable_name ]]; then
      value=${!variable_name}
    else
      value=
    fi
    if [[ -n $value ]]; then
      break
    fi

    if [[ $silent == true ]]; then
      if ! IFS= read -r -s -p "$prompt" value; then
        printf '\n' >&2
        printf 'Error: no input received for %s.\n' "$label" >&2
        return 1
      fi
      printf '\n'
    else
      if ! IFS= read -r -p "$prompt" value; then
        printf '\n' >&2
        printf 'Error: no input received for %s.\n' "$label" >&2
        return 1
      fi
    fi

    if [[ -z $value ]]; then
      printf 'Error: %s cannot be empty. Please try again.\n' "$label" >&2
      continue
    fi
    printf -v "$variable_name" '%s' "$value"
  done

  # shellcheck disable=SC2163
  export "$variable_name"
}

_rebuild_all_remove_password_artifacts() {
  local -a pipeline_status

  grep -RIlZ -- WIFI_PASSWORD . | xargs -0 -r rm -f --
  pipeline_status=("${PIPESTATUS[@]}")
  if ((pipeline_status[0] > 1 || pipeline_status[1] != 0)); then
    printf 'Could not clean all generated files containing WIFI_PASSWORD.\n' >&2
    return 1
  fi
}

_rebuild_all_board() {
  local board=$1 platform=$2 failure_status=$3 directory="build_$1"
  local -a entries

  printf 'Rebuilding %s\n' "$board"
  if ! mkdir -p "$directory"; then
    printf 'Could not create %s.\n' "$directory" >&2
    return "$failure_status"
  fi

  (
    cd -- "./$directory" || exit "$failure_status"
    entries=(*)
    if ((${#entries[@]})) && ! rm -rf -- "${entries[@]}"; then
      printf 'Could not clear %s.\n' "$directory" >&2
      exit "$failure_status"
    fi

    if cmake "-DPICO_BOARD=$board" "-DPICO_PLATFORM=$platform" -DCMAKE_BUILD_TYPE=Release .. &&
      cmake --build . -j16; then
      _rebuild_all_remove_password_artifacts || exit "$failure_status"
      exit 0
    fi

    _rebuild_all_remove_password_artifacts
    printf '%s build failed.\n' "$board" >&2
    exit "$failure_status"
  )
}

_rebuild_all_main() {
  local was_sourced=$1 password_mask

  if [[ -z ${WIFI_SSID:-} && $was_sourced == false ]]; then
    printf '%s\n' \
      'If you want prompted Wi-Fi SSID, password, and timezone values to remain available in this Bash session, run this script with:' \
      '  source ./rebuild-all.sh' \
      'Sourcing also runs the full rebuild; later sourced runs in this shell reuse the exported values.' >&2
  fi

  if ! _rebuild_all_prompt_required WIFI_SSID 'Wi-Fi SSID: ' 'Wi-Fi SSID'; then
    return 1
  fi
  printf 'Using Wi-Fi SSID: %s\n' "$WIFI_SSID"

  if ! _rebuild_all_prompt_required WIFI_PASSWORD 'Wi-Fi password: ' 'Wi-Fi password' true; then
    return 1
  fi
  printf -v password_mask '%*s' "${#WIFI_PASSWORD}" ''
  password_mask=${password_mask// /*}
  printf 'Using Wi-Fi password (masked): %s\n' "$password_mask"

  if ! _rebuild_all_prompt_required TZ 'Timezone string: ' 'timezone string'; then
    return 1
  fi
  printf 'Using CMake TZ string: %s\n' "$TZ"

  (
    shopt -u failglob
    if ! unset GLOBIGNORE; then
      printf 'Could not disable GLOBIGNORE for build cleanup.\n' >&2
      exit 1
    fi
    shopt -s dotglob nullglob
    _rebuild_all_board pico rp2040 2 || exit $?
    _rebuild_all_board pico_w rp2040 4 || exit $?
    _rebuild_all_board pico2 rp2350 6 || exit $?
    _rebuild_all_board pico2_w rp2350 8 || exit $?
  )
}

_rebuild_all_dispatch() {
  local was_sourced=$1 status

  _rebuild_all_main "$was_sourced"
  status=$?
  unset -f _rebuild_all_prompt_required _rebuild_all_remove_password_artifacts _rebuild_all_board _rebuild_all_main _rebuild_all_dispatch

  if [[ $was_sourced == true ]]; then
    return "$status"
  fi
  exit "$status"
}

if [[ ${BASH_SOURCE[0]} != "$0" ]]; then
  _rebuild_all_dispatch true
  return $?
else
  _rebuild_all_dispatch false
fi
