/*

See stm32g474.ld for the entire memory map.

*/

MEMORY
{
  FLASH (rx) : ORIGIN = 0x800c000, LENGTH = 0x4000
  RAM (rwx)  : ORIGIN = 0x20000200, LENGTH = 128k - (0x200+0x0)
}

ENTRY(MultiplexBootloader)

SECTIONS
{
    .text :
    {
        . = ALIGN(4);
        *bootloader.o(.multiplex_bootloader)
        KEEP(*bootloader.o(.text*))
        KEEP(*bootloader.o(.rodata*))
        *(.text*)
        *(.init)
        *(.fini)

        *(.rodata*)
        . = ALIGN(4);
    } >FLASH

    .ARM.extab :
    {
        *(.ARM.extab* .gnu.linkonce.armextab.*)
    } > FLASH

    /* ARM 异常展开索引表的起始地址。 */
    __exidx_start = .;
    .ARM.exidx :
    {
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    } > FLASH
    /* ARM 异常展开索引表的结束地址。 */
    __exidx_end = .;

    /* 闪存中只读内容的末尾，也是 .data 初始化镜像的起点。 */
    __etext = .;
    /* 启动代码复制初始化数据时使用的闪存源地址。 */
    _sidata = .;

    .data : AT (__etext)
    {
        /* 已初始化数据在 RAM 中的起始地址。 */
        __data_start__ = .;
        /* 启动代码复制初始化数据时使用的 RAM 目标地址。 */
        _sdata = .;
        *(vtable)
        *(.data*)

        . = ALIGN(8);
        /* preinit data */
        /* 预初始化函数指针表的起点。 */
        PROVIDE_HIDDEN (__preinit_array_start = .);
        KEEP(*(.preinit_array))
        /* 预初始化函数指针表的终点。 */
        PROVIDE_HIDDEN (__preinit_array_end = .);

        . = ALIGN(8);
        /* init data */
        /* 初始化函数指针表的起点。 */
        PROVIDE_HIDDEN (__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array))
        /* 初始化函数指针表的终点。 */
        PROVIDE_HIDDEN (__init_array_end = .);


        . = ALIGN(8);
        /* finit data */
        /* 终结函数指针表的起点。 */
        PROVIDE_HIDDEN (__fini_array_start = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array))
        /* 终结函数指针表的终点。 */
        PROVIDE_HIDDEN (__fini_array_end = .);

        KEEP(*(.jcr*))
        . = ALIGN(8);
        /* All data end */
        /* 已初始化数据在 RAM 中的结束地址。 */
        __data_end__ = .;
        /* 启动代码复制初始化数据时使用的结束地址。 */
        _edata = .;

    } > RAM

    .bss :
    {
        . = ALIGN(8);
        /* 启动时需要清零的 BSS 区起点。 */
        __bss_start__ = .;
        /* BSS 区起始地址的别名。 */
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(8);
        /* 启动时需要清零的 BSS 区终点。 */
        __bss_end__ = .;
        /* BSS 区结束地址的别名。 */
        _ebss = .;
    } > RAM

    .heap (COPY):
    {
        /* 静态数据结束后可用堆空间的起始地址。 */
        __end__ = .;
        /* 堆起始地址的兼容符号。 */
        end = __end__;
        *(.heap*)
        /* 链接时为堆预留的区域终点。 */
        __HeapLimit = .;
    } > RAM

    /* .stack_dummy section doesn't contains any symbols. It is only
     * used for linker to calculate size of stack sections, and assign
     * values to stack symbols later */
    .stack_dummy (COPY):
    {
        *(.stack*)
    } > RAM

    /* Set stack top to end of RAM, and stack limit move down by
     * size of stack_dummy section */
    /* RAM 末端，即栈的初始栈顶。 */
    __StackTop = ORIGIN(RAM) + LENGTH(RAM);
    /* 供启动代码使用的初始栈顶地址。 */
    _estack = __StackTop;
    /* 为向低地址增长的栈预留的最低地址。 */
    __StackLimit = __StackTop - SIZEOF(.stack_dummy);
    /* 为使用 __stack 符号的启动代码提供初始栈顶。 */
    PROVIDE(__stack = __StackTop);

    /* Check if data + heap + stack exceeds RAM limit */
    ASSERT(__StackLimit >= __HeapLimit, "region RAM overflowed with stack")
}
