# ============================================================
#  第 1 课的 Makefile
#
#  用法（在 mycar 目录下打开终端）：
#      make         编译，生成 car.hex
#      make flash   烧进板子
#      make clean   清理中间文件
# ============================================================

# 交叉编译器（安装 Arm GNU Toolchain 后自带）
CC      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size

# 芯片是 Cortex-M3 内核，用 Thumb 指令集
CPU     := -mcpu=cortex-m3 -mthumb

CFLAGS  := $(CPU) -O1 -g -Wall -Wextra -std=gnu11 \
           -ffunction-sections -fdata-sections

# -nostartfiles：入口由我们自己的启动文件提供
LDFLAGS := $(CPU) -TSTM32F103C8Tx_FLASH.ld \
           -specs=nano.specs -specs=nosys.specs \
           -Wl,--gc-sections -Wl,-Map=car.map -nostartfiles

# 这一课只有两个 .o：芯片启动文件 + 我们的 main
OBJS    := startup_stm32f103xb.o main.o

# 烧录工具（你电脑上的位置）
FLASHER := E:/Program Files/STMicroelectronics/STM32Cube/STM32CubeProgrammer/bin/STM32_Programmer_CLI.exe

.PHONY: all flash clean

all: car.hex

# 启动文件：芯片上电后先跳到这里，再由它调用 main()
startup_stm32f103xb.o: startup_stm32f103xb.s
	$(CC) $(CPU) -c $< -o $@

# 我们的程序。先把 CFLAGS/BASE 打印出来，方便排错
main.o: main.c reg.h pin.h
	@echo "CC  main.c"
	@$(CC) $(CFLAGS) -c $< -o $@

car.elf: $(OBJS)
	@echo "LD  car.elf"
	@$(CC) $(OBJS) $(LDFLAGS) -o $@
	@$(SIZE) $@

car.hex: car.elf
	@$(OBJCOPY) -O ihex $< $@
	@echo ""
	@echo "编译成功！下一步：make flash"

flash: car.hex
	"$(FLASHER)" -c port=SWD mode=UR reset=HWrst -w car.hex -v -rst

clean:
	-rm -f *.o *.elf *.hex *.map
