# helper: flash, then print the log for N seconds (run with: bash tools/flash_log.sh N)
cd "$(dirname "$0")/.." && powershell.exe -NoProfile -ExecutionPolicy Bypass -File flash.ps1 2>&1 | grep -E "error|warning:|FAILED|^OK|binary size" ; python tools/log.py "${1:-20}" COM59 --reset | grep -vE "wifi|phy|pp:|net80211" | sed -n '/=== netmap/,$p'
