uint8 WRITE=1
uint8 READ=2
uint8 PROVIDE=3
uint8 ACCEPT_WRITE=4
uint8 SEND=5
uint8 ACCEPT_SILENT=6
uint8 operation
# Target follower id (leader only). 2-bit address: 0-3.
uint8 peer_id
# WRITE/PROVIDE: up to the selected frame limit (legacy 15, whole_task 255).
# SEND: one WRITE without waiting for ACK (application control command).
# READ/ACCEPT_WRITE/ACCEPT_SILENT: empty. ACCEPT_SILENT consumes without ACK.
string bits
# PROVIDE uses DATA_REQUEST token; both ACCEPT operations use DATA_RECEIVED token.
string request_id
