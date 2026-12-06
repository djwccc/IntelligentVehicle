# ---------------------------------------------------------------------------
#  STM32F103C8T6 智能小车固件 Makefile（双板：前桥 + 后桥）
#
#  用法：
#     make                编译两块板的固件（build/front、build/rear）
#     make front          只编译前桥（master，接视觉）
#     make rear           只编译后桥（slave）
#     make clean          清理
#     make size           看当前 VARIANT 的 Flash/RAM 占用
#     make flash          烧录当前 VARIANT（默认 front）
#     make flash VARIANT=rear
#     make test           在 PC 上编译并运行协议单元测试（不需要开发板）
#
#  两块板的代码完全一样，只靠两个宏区分：
#     CAR_AXLE       0=前桥 1=后桥   （决定麦轮逆解用哪组公式）
#     CAR_IS_MASTER  1=接视觉并下发给后桥 0=只跟随后桥指令
#
#  依赖：arm-none-eabi-gcc + make
# ---------------------------------------------------------------------------

VARIANT ?= front

ifeq ($(VARIANT),rear)
  DEFS_VARIANT := -DCAR_AXLE=1 -DCAR_IS_MASTER=0
else ifeq ($(VARIANT),front)
  DEFS_VARIANT := -DCAR_AXLE=0 -DCAR_IS_MASTER=1
else
  $(error VARIANT 只能是 front 或 rear，当前是 "$(VARIANT)")
endif

TARGET      := car_$(VARIANT)
BUILD_DIR   := build/$(VARIANT)
OBJ_DIR     := $(BUILD_DIR)/obj

C_SOURCES   := $(wildcard src/*.c)
ASM_SOURCES := startup_stm32f103xb.s

# 下面那条启动文件规则会抢走「默认目标」，这里显式钉住默认目标
.DEFAULT_GOAL := all

# NTFS 上 ".S" 和 ".s" 是同一个文件。make 的隐式规则会执行
#   gcc -E startup_stm32f103xb.S > startup_stm32f103xb.s
# 读的同时把输出重定向到同一个文件，结果启动文件被清空（make -B 时必现）。
# 用一条空规则把这个目标钉死，禁止任何隐式规则碰它。
startup_stm32f103xb.s: ;

PREFIX      := arm-none-eabi-
CC          := $(PREFIX)gcc
AS          := $(PREFIX)gcc -x assembler-with-cpp
CP          := $(PREFIX)objcopy
SZ          := $(PREFIX)size

MCU         := -mcpu=cortex-m3 -mthumb
OPT         := -O2 -g3
DEFS        := $(DEFS_VARIANT)
INCS        := -Iinc

CFLAGS      := $(MCU) $(DEFS) $(INCS) $(OPT) \
               -std=gnu11 -Wall -Wextra -Wshadow -Wdouble-promotion \
               -ffunction-sections -fdata-sections -fno-common \
               -MMD -MP
ASFLAGS     := $(MCU) $(OPT) -Wall
LDSCRIPT    := STM32F103C8Tx_FLASH.ld
LDFLAGS     := $(MCU) -T$(LDSCRIPT) \
               -specs=nano.specs -specs=nosys.specs \
               -Wl,--gc-sections -Wl,-Map=$(BUILD_DIR)/$(TARGET).map \
               -Wl,--print-memory-usage -nostartfiles

# --- shell / 目录操作 ---
# EIDE 自带的 make 是 msys 版，默认用 /bin/sh 执行 recipe，所以这里统一用
# POSIX 写法（mkdir -p / rm -rf）。如果你用 mingw32-make（cmd 作 shell），
# 把下面两行换成 cmd 语法即可：
#   MKDIR = if not exist "$(1)" mkdir "$(1)"
#   RMDIR = if exist "$(1)" rmdir /s /q "$(1)"
MKDIR   = mkdir -p $(1)
RMDIR   = rm -rf $(1)

OBJECTS := $(addprefix $(OBJ_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
OBJECTS += $(addprefix $(OBJ_DIR)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.c src
vpath %.s .

# ---------------------------------------------------------------------------
.PHONY: all front rear image clean size flash flash-cp test blink flash-blink demo flash-demo motortest flash-motortest stage flash-stage walk flash-walk chantest flash-chantest spdtest flash-spdtest encprobe flash-encprobe

# 默认两块板都编。front/rear 各自用不同的 VARIANT 递归调用自己，
# 所以真正的编译目标叫 image（不叫 all，否则会无限递归）。
all: front rear

front:
	@sh -c 'make --no-print-directory VARIANT=front image'

rear:
	@sh -c 'make --no-print-directory VARIANT=rear image'

image: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin

$(OBJ_DIR)/%.o: %.c | $(OBJ_DIR)
	@echo "  CC   [$@]"
	@$(CC) -c $(CFLAGS) $< -o $@

$(OBJ_DIR)/%.o: %.s | $(OBJ_DIR)
	@echo "  AS   [$@]"
	@$(AS) -c $(ASFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) Makefile
	@echo "  LD   $@"
	@$(CC) $(OBJECTS) $(LDFLAGS) -o $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf
	@echo "  HEX  $@"
	@$(CP) -O ihex $< $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf
	@echo "  BIN  $@"
	@$(CP) -O binary -S $< $@

$(OBJ_DIR):
	@$(call MKDIR,$(OBJ_DIR))

size: $(BUILD_DIR)/$(TARGET).elf
	@$(SZ) $<

# OpenOCD 路径：按自己电脑改，或在命令行 make flash OPENOCD=...
OPENOCD     ?= openocd
OPENOCD_CFG ?= -f interface/stlink.cfg -f target/stm32f1x.cfg

flash: $(BUILD_DIR)/$(TARGET).elf
	$(OPENOCD) $(OPENOCD_CFG) -c "program $< verify reset exit"

# 用 STM32CubeProgrammer 的命令行烧录。
# openocd 报 "Error: open failed"（STM32CubeProgrammer 占着 ST-Link，或者
# ST-Link 的驱动不是 WinUSB）时，用这一条代替上面的 flash：
#     make flash-cp              烧当前 VARIANT
#     make flash-cp VARIANT=rear
# 装在别处就覆盖路径：make flash-cp STM32_CLI="D:/xxx/STM32_Programmer_CLI.exe"
STM32_CLI ?= E:/Program Files/STMicroelectronics/STM32Cube/STM32CubeProgrammer/bin/STM32_Programmer_CLI.exe

flash-cp: $(BUILD_DIR)/$(TARGET).hex
	"$(STM32_CLI)" -c port=SWD mode=UR reset=HWrst -w $< -v -rst

clean:
	@$(call RMDIR,build)
	@echo "clean done"

# ---------------------------------------------------------------------------
# 最小固件 blink：只让 LED 闪，用来判断「板子到底有没有在跑」
#
#   make blink                生成 build/blink/blink.hex
#   make flash-blink          用 CubeProgrammer 烧进去
#
# 它不配时钟、不开中断、不碰任何外设，所以能闪就说明芯片/供电/BOOT0/
# 烧录这一整条链都没问题；不闪就是纯硬件问题，别再怀疑固件。
# ---------------------------------------------------------------------------
BLINK_DIR := build/blink

blink:
	@$(call MKDIR,$(BLINK_DIR))
	@echo "  AS   [$(BLINK_DIR)/startup.o]"
	@$(AS) -c $(ASFLAGS) startup_stm32f103xb.s -o $(BLINK_DIR)/startup.o
	@echo "  CC   [$(BLINK_DIR)/blink_main.o]"
	@$(CC) -c $(MCU) -Iinc $(OPT) -std=gnu11 -Wall -Wextra test/blink_main.c -o $(BLINK_DIR)/blink_main.o
	@echo "  LD   $(BLINK_DIR)/blink.elf"
	@$(CC) $(BLINK_DIR)/startup.o $(BLINK_DIR)/blink_main.o $(MCU) -T$(LDSCRIPT) \
	    -specs=nano.specs -specs=nosys.specs -Wl,--gc-sections \
	    -Wl,-Map=$(BLINK_DIR)/blink.map -Wl,--print-memory-usage -nostartfiles \
	    -o $(BLINK_DIR)/blink.elf
	@echo "  HEX  $(BLINK_DIR)/blink.hex"
	@$(CP) -O ihex $(BLINK_DIR)/blink.elf $(BLINK_DIR)/blink.hex
	@echo "done: $(BLINK_DIR)/blink.hex"

flash-blink: blink
	"$(STM32_CLI)" -c port=SWD mode=UR reset=HWrst -w $(BLINK_DIR)/blink.hex -v -rst

# ---------------------------------------------------------------------------
# 自走演示固件 demo：一接电就前进/后退/左转/右转，不需要串口和视觉
#
#   make demo                 生成 build/demo/demo.hex
#   make flash-demo           用 CubeProgrammer 烧进去
#
# 它用的是正式的 motor/encoder/pid/board，只把 main 换成写死的动作表，
# 所以电机方向、编码器方向、PID 闭环这些问题都能在这里一次性看清。
# ---------------------------------------------------------------------------
DEMO_DIR := build/demo

demo:
	@$(call MKDIR,$(DEMO_DIR))
	@$(AS) -c $(ASFLAGS) startup_stm32f103xb.s -o $(DEMO_DIR)/startup.o
	@for f in $(filter-out src/main.c,$(C_SOURCES)) test/demo_main.c; do \
	    echo "  CC   [$$f]"; \
	    $(CC) -c $(MCU) -Iinc $(OPT) -std=gnu11 -Wall -Wextra -Wshadow \
	        -Wdouble-promotion -ffunction-sections -fdata-sections -fno-common \
	        $$f -o $(DEMO_DIR)/$$(basename $$f .c).o || exit 1; \
	done
	@echo "  LD   $(DEMO_DIR)/demo.elf"
	@$(CC) $(DEMO_DIR)/*.o $(MCU) -T$(LDSCRIPT) \
	    -specs=nano.specs -specs=nosys.specs -Wl,--gc-sections \
	    -Wl,-Map=$(DEMO_DIR)/demo.map -Wl,--print-memory-usage -nostartfiles \
	    -o $(DEMO_DIR)/demo.elf
	@echo "  HEX  $(DEMO_DIR)/demo.hex"
	@$(CP) -O ihex $(DEMO_DIR)/demo.elf $(DEMO_DIR)/demo.hex
	@echo "done: $(DEMO_DIR)/demo.hex"

flash-demo: demo
	"$(STM32_CLI)" -c port=SWD mode=UR reset=HWrst -w $(DEMO_DIR)/demo.hex -v -rst

# ---------------------------------------------------------------------------
# 最粗暴的电机测试 motortest：不切 PLL、不开中断、不用编码器和 PID
#
#   make motortest      生成 build/motortest/motortest.hex
#   make flash-motortest
#
# 只有几十行，全部直接写寄存器。它转不起来就是硬件/供电/BOOT0 的问题，
# 跟上层代码无关。
# ---------------------------------------------------------------------------
MT_DIR := build/motortest

motortest:
	@$(call MKDIR,$(MT_DIR))
	@$(AS) -c $(ASFLAGS) startup_stm32f103xb.s -o $(MT_DIR)/startup.o
	@echo "  CC   [test/motor_test.c]"
	@$(CC) -c $(MCU) -Iinc $(OPT) -std=gnu11 -Wall -Wextra test/motor_test.c -o $(MT_DIR)/motor_test.o
	@echo "  LD   $(MT_DIR)/motortest.elf"
	@$(CC) $(MT_DIR)/startup.o $(MT_DIR)/motor_test.o $(MCU) -T$(LDSCRIPT) \
	    -specs=nano.specs -specs=nosys.specs -Wl,--gc-sections \
	    -Wl,-Map=$(MT_DIR)/motortest.map -Wl,--print-memory-usage -nostartfiles \
	    -o $(MT_DIR)/motortest.elf
	@echo "  HEX  $(MT_DIR)/motortest.hex"
	@$(CP) -O ihex $(MT_DIR)/motortest.elf $(MT_DIR)/motortest.hex
	@echo "done: $(MT_DIR)/motortest.hex"

flash-motortest: motortest
	"$(STM32_CLI)" -c port=SWD mode=UR reset=HWrst -w $(MT_DIR)/motortest.hex -v -rst

# ---------------------------------------------------------------------------
# 分阶段自检 stage：用「轮子」当指示灯，报到卡在哪一步
#
#   make stage          生成 build/stage/stage.hex
#   make flash-stage    烧进去
#
# 上电后轮子会「哒 N 下」，N 表示有几步初始化跑通了：
#   哒            = 裸 PWM 通了（程序在跑）
#   哒哒          = 时钟初始化返回了（晶振坏了也能退到 8MHz）
#   哒哒哒        = GPIO 初始化返回了
#   哒哒哒哒      = SysTick 在走（millis 会涨）
# 然后进入「正转 1 秒 / 反转 1 秒」。
# 如果只往一个方向转不回头，说明 SysTick 没走。
# ---------------------------------------------------------------------------
STAGE_DIR := build/stage

stage:
	@$(call MKDIR,$(STAGE_DIR))
	@$(AS) -c $(ASFLAGS) startup_stm32f103xb.s -o $(STAGE_DIR)/startup.o
	@for f in src/board.c test/stage_main.c; do \
	    echo "  CC   [$$f]"; \
	    $(CC) -c $(MCU) -Iinc $(OPT) -std=gnu11 -Wall -Wextra -Wshadow \
	        -ffunction-sections -fdata-sections -fno-common \
	        $$f -o $(STAGE_DIR)/$$(basename $$f .c).o || exit 1; \
	done
	@echo "  LD   $(STAGE_DIR)/stage.elf"
	@$(CC) $(STAGE_DIR)/*.o $(MCU) -T$(LDSCRIPT) \
	    -specs=nano.specs -specs=nosys.specs -Wl,--gc-sections \
	    -Wl,-Map=$(STAGE_DIR)/stage.map -Wl,--print-memory-usage -nostartfiles \
	    -o $(STAGE_DIR)/stage.elf
	@echo "  HEX  $(STAGE_DIR)/stage.hex"
	@$(CP) -O ihex $(STAGE_DIR)/stage.elf $(STAGE_DIR)/stage.hex
	@echo "done: $(STAGE_DIR)/stage.hex"

flash-stage: stage
	"$(STM32_CLI)" -c port=SWD mode=UR reset=HWrst -w $(STAGE_DIR)/stage.hex -v -rst

# ---------------------------------------------------------------------------
# 保底固件 walk：纯寄存器，不碰 board.c / motor.c / pwm.c
#
#   make walk          生成 build/walk/walk.hex
#   make flash-walk
#
# 它的依赖程度和 motor_test 一样低（motor_test 已经在你车上验证过能转），
# 所以这个一定能跑。作用是：先让车按动作表走起来，再往上一层一层加回去。
# ---------------------------------------------------------------------------
WALK_DIR := build/walk

walk:
	@$(call MKDIR,$(WALK_DIR))
	@$(AS) -c $(ASFLAGS) startup_stm32f103xb.s -o $(WALK_DIR)/startup.o
	@echo "  CC   [test/walk_main.c]"
	@$(CC) -c $(MCU) -Iinc $(OPT) -std=gnu11 -Wall -Wextra test/walk_main.c -o $(WALK_DIR)/walk_main.o
	@echo "  LD   $(WALK_DIR)/walk.elf"
	@$(CC) $(WALK_DIR)/startup.o $(WALK_DIR)/walk_main.o $(MCU) -T$(LDSCRIPT) \
	    -specs=nano.specs -specs=nosys.specs -Wl,--gc-sections \
	    -Wl,-Map=$(WALK_DIR)/walk.map -Wl,--print-memory-usage -nostartfiles \
	    -o $(WALK_DIR)/walk.elf
	@echo "  HEX  $(WALK_DIR)/walk.hex"
	@$(CP) -O ihex $(WALK_DIR)/walk.elf $(WALK_DIR)/walk.hex
	@echo "done: $(WALK_DIR)/walk.hex"

flash-walk: walk
	"$(STM32_CLI)" -c port=SWD mode=UR reset=HWrst -w $(WALK_DIR)/walk.hex -v -rst

# ---------------------------------------------------------------------------
# 单通道测试 chantest：A 通道转一下、B 通道转一下，轮流来
#
#   make chantest          生成 build/chantest/chantest.hex
#   make flash-chantest
#
# 用来回答「到底是哪个通道坏了」：A 段（LED 亮）右轮该转，
# B 段（LED 灭）左轮该转。哪段不动就是哪个通道的问题。
# ---------------------------------------------------------------------------
CHANT_DIR := build/chantest

chantest:
	@$(call MKDIR,$(CHANT_DIR))
	@$(AS) -c $(ASFLAGS) startup_stm32f103xb.s -o $(CHANT_DIR)/startup.o
	@echo "  CC   [test/chan_test.c]"
	@$(CC) -c $(MCU) -Iinc $(OPT) -std=gnu11 -Wall -Wextra test/chan_test.c -o $(CHANT_DIR)/chan_test.o
	@echo "  LD   $(CHANT_DIR)/chantest.elf"
	@$(CC) $(CHANT_DIR)/startup.o $(CHANT_DIR)/chan_test.o $(MCU) -T$(LDSCRIPT) \
	    -specs=nano.specs -specs=nosys.specs -Wl,--gc-sections \
	    -Wl,-Map=$(CHANT_DIR)/chantest.map -Wl,--print-memory-usage -nostartfiles \
	    -o $(CHANT_DIR)/chantest.elf
	@echo "  HEX  $(CHANT_DIR)/chantest.hex"
	@$(CP) -O ihex $(CHANT_DIR)/chantest.elf $(CHANT_DIR)/chantest.hex
	@echo "done: $(CHANT_DIR)/chantest.hex"

flash-chantest: chantest
	"$(STM32_CLI)" -c port=SWD mode=UR reset=HWrst -w $(CHANT_DIR)/chantest.hex -v -rst

# ---------------------------------------------------------------------------
# 测速固件 spdtest：固定占空比转起来，只报告两轮实测速度
#
#   make spdtest          生成 build/spdtest/spd_test.hex
#   make flash-spdtest
#
# 用来看「同一个占空比，左轮和右轮到底差多少」。里面没有协议、没有 PID，
# 所以测出来的差异只可能来自电机/减速箱/编码器/轮子，不是控制逻辑。
# 两块板都烧同一个 hex，分别接调试口 PB6 读数字。
# ---------------------------------------------------------------------------
SPD_DRIVE ?= 1
SPD_DIR := build/spdtest$(if $(filter 0,$(SPD_DRIVE)),_idle)

spdtest:
	@$(call MKDIR,$(SPD_DIR))
	@$(AS) -c $(ASFLAGS) startup_stm32f103xb.s -o $(SPD_DIR)/startup.o
	@for f in src/board.c src/pwm.c src/motor.c src/encoder.c src/uart.c test/spd_test.c; do \
	    echo "  CC   [$$f]"; \
	    $(CC) -c $(MCU) -Iinc $(OPT) -DSPD_DRIVE=$(SPD_DRIVE) -std=gnu11 -Wall -Wextra -Wshadow \
	        -ffunction-sections -fdata-sections -fno-common \
	        $$f -o $(SPD_DIR)/$$(basename $$f .c).o || exit 1; \
	done
	@echo "  LD   $(SPD_DIR)/spd_test.elf"
	@$(CC) $(SPD_DIR)/*.o $(MCU) -T$(LDSCRIPT) \
	    -specs=nano.specs -specs=nosys.specs -Wl,--gc-sections \
	    -Wl,-Map=$(SPD_DIR)/spd_test.map -Wl,--print-memory-usage -nostartfiles \
	    -o $(SPD_DIR)/spd_test.elf
	@echo "  HEX  $(SPD_DIR)/spd_test.hex"
	@$(CP) -O ihex $(SPD_DIR)/spd_test.elf $(SPD_DIR)/spd_test.hex
	@echo "done: $(SPD_DIR)/spd_test.hex"

flash-spdtest: spdtest
	"$(STM32_CLI)" -c port=SWD mode=UR reset=HWrst -w $(SPD_DIR)/spd_test.hex -v -rst

# ---------------------------------------------------------------------------
# 编码器引脚电平探针 encprobe：不启用定时器，只读 PA0/PA1/PA6/PA7
#
#   make encprobe          生成 build/encprobe/enc_probe.hex
#   make flash-encprobe
#
# 用来分清「信号没到板子」和「定时器没数到」：
# 手转轮子时这里能看到电平跳变，就说明编码器是好的、问题在代码。
# ---------------------------------------------------------------------------
EP_DIR := build/encprobe

encprobe:
	@$(call MKDIR,$(EP_DIR))
	@$(AS) -c $(ASFLAGS) startup_stm32f103xb.s -o $(EP_DIR)/startup.o
	@for f in src/board.c src/uart.c test/enc_probe.c; do \
	    echo "  CC   [$$f]"; \
	    $(CC) -c $(MCU) -Iinc $(OPT) -std=gnu11 -Wall -Wextra -Wshadow \
	        -ffunction-sections -fdata-sections -fno-common \
	        $$f -o $(EP_DIR)/$$(basename $$f .c).o || exit 1; \
	done
	@echo "  LD   $(EP_DIR)/enc_probe.elf"
	@$(CC) $(EP_DIR)/*.o $(MCU) -T$(LDSCRIPT) \
	    -specs=nano.specs -specs=nosys.specs -Wl,--gc-sections \
	    -Wl,-Map=$(EP_DIR)/enc_probe.map -Wl,--print-memory-usage -nostartfiles \
	    -o $(EP_DIR)/enc_probe.elf
	@echo "  HEX  $(EP_DIR)/enc_probe.hex"
	@$(CP) -O ihex $(EP_DIR)/enc_probe.elf $(EP_DIR)/enc_probe.hex
	@echo "done: $(EP_DIR)/enc_probe.hex"

flash-encprobe: encprobe
	"$(STM32_CLI)" -c port=SWD mode=UR reset=HWrst -w $(EP_DIR)/enc_probe.hex -v -rst

# ---------------------------------------------------------------------------
# 主机端单元测试：直接在 PC 上编译 protocol.c，验证两种帧的解析逻辑
# 不依赖开发板，也不需要交叉工具链
# ---------------------------------------------------------------------------
HOST_CC     ?= gcc
TEST_DIR    := build/host
TEST_SRCS   := ../tests/test_protocol_host.c src/protocol.c

test:
	@$(call MKDIR,$(TEST_DIR))
	$(HOST_CC) -std=c11 -Wall -Wextra -Iinc -I../tests $(TEST_SRCS) -o $(TEST_DIR)/test_protocol
	$(TEST_DIR)/test_protocol

-include $(OBJECTS:.o=.d)
