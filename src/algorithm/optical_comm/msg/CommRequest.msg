uint8 WRITE=1
uint8 READ=2
uint8 PROVIDE=3
uint8 ACCEPT_WRITE=4
uint8 operation
# Target follower id (leader only). 2-bit address: 0-3.
uint8 peer_id
# WRITE/PROVIDE: up to the selected frame limit (legacy 15, whole_task 255).
# READ and ACCEPT_WRITE: empty. ACCEPT_WRITE approves a received whole task.
string bits
# PROVIDE uses DATA_REQUEST token; ACCEPT_WRITE uses DATA_RECEIVED token.
string request_id
