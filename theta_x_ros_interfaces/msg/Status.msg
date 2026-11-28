string mode
string holder
float64 lease_expires_at_monotonic
bool recording
bool stream_available
string ended_preview_holder
string preview_end_reason
string capture_state
int32 battery_percent
int32 recording_seconds_left
int32 sleep_delay_seconds
int32 auto_power_off_delay_seconds

int32 battery_status_code
string battery_status
int64 error_info
string[] error_flags
bool board_temperature_warning
uint64 health_stamp_ns
string power_off_cause
# 0xD006 flags by Ricoh's shootable state: the camera powers off, cannot shoot, or still shoots.
string[] power_off_flags
string[] not_shootable_flags
string[] warning_flags
# 0x5002 FunctionalMode (-1 unread); shooting over USB is allowed only at 0.
int32 functional_mode
bool usb_shooting_allowed
# Video mode only, else -1: elapsed clip time 0xD809, recordable video left in storage 0xD80D.
int32 recording_elapsed_seconds
int32 remaining_video_seconds
# 0x1004/0x1005 through gphoto2 --storage-info, read at most every 10 s and not during a stream:
# "internal", "sd", "unknown" or "unavailable"; -1 when unread; storage_stamp_ns 0 when unread.
string storage
bool storage_usable
int64 storage_total_bytes
int64 storage_free_bytes
int64 remaining_shots
uint64 storage_stamp_ns
