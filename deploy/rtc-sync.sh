#!/bin/bash
# 从 4G 模块获取蜂窝网络时间, 校正系统时钟并写回两个 RTC。
# RTC 断电失效时, 每次开机仍可自动恢复到正确日期。
set -u

WAIT_SECONDS="${RTC_SYNC_WAIT_SECONDS:-60}"
MIN_VALID_EPOCH=1735689600          # 2025-01-01 00:00:00 UTC
STEP_THRESHOLD=3                    # 系统时间偏差超过该秒数才跳变

log() {
  echo "[rtc-sync] $*"
}

if ! command -v mmcli >/dev/null 2>&1; then
  log "未找到 mmcli, 无法读取 4G 网络时间"
  exit 1
fi

network_time=""
deadline=$((SECONDS + WAIT_SECONDS))
while [ "$SECONDS" -lt "$deadline" ]; do
  network_time=$(mmcli -m any --time 2>/dev/null |
    awk '/^[[:space:]]*Time[[:space:]]*\|/ {
      sub(/^.*current:[[:space:]]*/, "")
      print
      exit
    }')
  target_epoch=$(date -d "$network_time" +%s 2>/dev/null || true)
  if [ -n "$network_time" ] && [ -n "$target_epoch" ] \
      && [ "$target_epoch" -ge "$MIN_VALID_EPOCH" ]; then
    break
  fi
  network_time=""
  sleep 2
done

if [ -z "$network_time" ]; then
  log "${WAIT_SECONDS}s 内未取得有效的 4G 网络时间"
  exit 1
fi

current_epoch=$(date +%s)
delta=$((target_epoch - current_epoch))
absolute_delta=${delta#-}
if [ "$current_epoch" -lt "$MIN_VALID_EPOCH" ] || [ "$absolute_delta" -gt "$STEP_THRESHOLD" ]; then
  date -s "$network_time" >/dev/null
  log "系统时间已从 4G 网络校正: $(date '+%Y-%m-%d %H:%M:%S %Z') (原偏差 ${delta}s)"
else
  log "系统时间与 4G 网络一致 (偏差 ${delta}s), 不跳变"
fi

synced=0
for rtc in /dev/rtc0 /dev/rtc1; do
  if [ -e "$rtc" ]; then
    if hwclock --systohc --utc --rtc="$rtc"; then
      log "已写入 $rtc: $(hwclock --show --utc --rtc="$rtc" 2>/dev/null)"
      synced=$((synced + 1))
    else
      log "写入 $rtc 失败"
    fi
  fi
done

if [ "$synced" -eq 0 ]; then
  log "没有可用的 RTC 设备"
  exit 1
fi
exit 0
