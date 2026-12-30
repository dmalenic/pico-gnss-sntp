#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
#

usage() {
  printf 'Usage: %s <serial-device> <output-file>\n' "${0##*/}" >&2
}

if [[ $# -ne 2 || -z $1 || -z $2 ]]; then
  usage
  exit 2
fi

serial_device=$1
output_file=$2

if ! : >> "$output_file"; then
  printf 'Cannot open output file: %s\n' "$output_file" >&2
  exit 1
fi

retry_message_reported=false
while :; do
  if [[ -e $serial_device ]]; then
    if stty -F "$serial_device" 115200 raw -echo 2>/dev/null; then
      retry_message_reported=false
      cat "$serial_device" >> "$output_file"
    elif [[ $retry_message_reported == false ]]; then
      printf 'Cannot configure %s; waiting 1 second before retrying\n' "$serial_device" >&2
      retry_message_reported=true
    fi
  elif [[ $retry_message_reported == false ]]; then
    printf '%s does not exist; waiting 1 second before retrying\n' "$serial_device" >&2
    retry_message_reported=true
  fi

  sleep 1
done