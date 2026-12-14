// ============================================================
// TJC USART HMI screen - power-on init (Program.s)
// recmod=0 (passive/command mode): MCU sends native ASCII
// commands such as "sys0=1" terminated by FF FF FF.
// ============================================================

// MCU -> screen status variables (4-byte signed int)
// sys2 starts at 9 (sentinel != 0/4/5); handled values reset to 9.
int sys0=0,sys1=0,sys2=9

int busy=0       // 1 = waiting for RFID result
int online=0     // 1 = MCU handshake ACK received (sys0=1)
int tick=0       // screen-side fallback timeout counter (seconds)
int ui_ready=0   // 1 = initial control texts set

// Serial parameters: must match MCU USART3
bauds=115200
dim=100
recmod=0         // passive string-command parsing mode

page main        // enter main page; code after page does not run
