.syntax unified
.cpu cortex-m4
.thumb_func

.global HardFault_Handler
.extern hard_fault_handler_c

@ 根据异常返回值选择主栈或进程栈，将栈帧地址放入 R0 后交给 C 处理函数。
HardFault_Handler:
  TST LR, #4
  ITE EQ
  MRSEQ R0, MSP
  MRSNE R0, PSP
  B hard_fault_handler_c
