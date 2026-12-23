# Build with the Arm GNU toolchain (arm-none-eabi-gcc):  make      -> build/car.elf, car.bin, car.hex
# PC checks (no hardware):                                make test -> host compile of all sources + corridor simulation sweep
CC      = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy
CFLAGS  = -mcpu=cortex-m3 -mthumb -O2 -g -Wall -Wextra -ffunction-sections -fdata-sections -Iinc
LDFLAGS = -T stm32f103rb.ld -nostartfiles -Wl,--gc-sections -Wl,-Map=build/car.map -lgcc -lm
SRC     = src/startup.c src/hal.c src/sensors.c src/control.c src/main.c

all: build/car.bin
build/car.elf: $(SRC) inc/*.h stm32f103rb.ld
	mkdir -p build
	$(CC) $(CFLAGS) $(SRC) $(LDFLAGS) -o $@
build/car.bin: build/car.elf
	$(OBJCOPY) -O binary $< $@
	$(OBJCOPY) -O ihex $< build/car.hex

HOSTCC = gcc
test:
	$(HOSTCC) -DHOST_TEST -Wall -Wextra -Iinc test/host_regs.c src/hal.c src/sensors.c src/control.c src/main.c -lm -o test/host_build.exe
	$(HOSTCC) -O2 -Wall -Iinc test/sim.c src/control.c -lm -o test/sim.exe
	sh test/sweep.sh
clean:
	rm -rf build test/*.exe
