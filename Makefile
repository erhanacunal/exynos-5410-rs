# Run `make` targets from the workspace root. On Windows: make.ps1, same targets.
export PATH := $(HOME)/.cargo/bin:$(PATH)

# Application to package: make img APP=uart_boot
APP        ?= hello_world
OUT        := target/armv7a-none-eabihf/release
ELF        := $(OUT)/$(APP)
BIN        := $(OUT)/$(APP).bin
IMG        := $(OUT)/$(APP).img
TAR        := $(OUT)/$(APP).tar.md5
TOOLS       = $(shell rustc --print sysroot)/lib/rustlib/$(shell rustc -vV | sed -n 's/host: //p')/bin
# The BOOT partition is 8 MiB, one 2048-byte header page first.
MAX_SIZE   := $$(( 8 * 1024 * 1024 - 2048 ))
# make send APP=cpu_test PORT=/dev/ttyUSB0 [WAIT=30] [MONITOR=1]
# make send APP=cpu_test HOST=192.168.88.160 [WAIT=30]   (over WiFi: tools/httpboot.py)
PORT       ?= $(EXYNOS_PORT)
HOST       ?= $(EXYNOS_HOST)

.PHONY: build bin img tar flash send disasm clean

# The application alone, with its own features of exynos_5410_rs: a build of the whole
# workspace unites them, and `heap` / `user` link `alloc` into applications with no allocator.
build:
	cargo build --release -p $(APP)

bin: build
	$(TOOLS)/rust-objcopy -O binary $(ELF) $(BIN)
	@size=$$(stat -c %s $(BIN)); echo "$(BIN): $$size bytes"; \
	if [ $$size -gt $(MAX_SIZE) ]; then echo "error: larger than the BOOT partition"; exit 1; fi

img: bin
	python3 tools/mkbootimg.py --kernel $(BIN) -o $(IMG)

tar: img
	mkdir -p $(OUT)/odin && cp $(IMG) $(OUT)/odin/boot.img
	python3 tools/odintar.py -o $(TAR) $(OUT)/odin/boot.img

# The phone in download mode (volume down + home + power, then volume up).
flash: img
	heimdall flash --BOOT $(IMG)

send: bin
ifneq ($(HOST),)
	python3 tools/httpboot.py --host $(HOST) $(if $(WAIT),--wait $(WAIT)) $(BIN)
	$(if $(MONITOR),python3 tools/uartboot.py --port $(PORT) --monitor)
else
	python3 tools/uartboot.py --port $(PORT) $(if $(WAIT),--wait $(WAIT)) $(if $(MONITOR),--monitor) $(BIN)
endif

disasm: build
	@$(TOOLS)/llvm-nm $(ELF) | grep -E ' (_start|__exynos_vectors|__image_end|__bss_start|__stacks_end)$$'
	@echo; echo "--- _start: zImage header, the data words at 0x24-0x33 are not code"
	@$(TOOLS)/llvm-objdump -d --no-show-raw-insn --mattr=+virtualization --disassemble-symbols=_start $(ELF) | sed -n '/<_start>:/,$$p'
	@echo; echo "--- entry code up to main"
	@$(TOOLS)/llvm-objdump -d --no-show-raw-insn --mattr=+virtualization --disassemble-symbols=__exynos_boot,__exynos_relocated $(ELF) | grep -E '^[0-9a-f]+( <|:)'
	@echo; echo "--- vector table"
	@$(TOOLS)/llvm-objdump -d --no-show-raw-insn --mattr=+virtualization --disassemble-symbols=__exynos_vectors $(ELF) | sed -n '/<__exynos_vectors>:/,$$p'

clean:
	cargo clean
