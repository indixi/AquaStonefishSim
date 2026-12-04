uint8 WRITE=1
uint8 READ=2
uint8 PROVIDE=3
uint8 operation
# Target follower id (leader only). 2-bit address: 0-3.
uint8 peer_id
# WRITE: 1-15 business bits. READ: empty. PROVIDE: 0-15 reply bits.
string bits
# Caller correlation ID; for PROVIDE use the DATA_REQUEST event's request_id.
string request_id
