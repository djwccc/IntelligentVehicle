# 仓库根目录的便捷入口：一条命令跑完所有能自动验证的东西
#
#   make          编译固件 + 跑全部测试
#   make fw       只编译固件
#   make test     只跑测试（C + Python）
#   make demo     生成一段回放数据并统计（不需要任何硬件）
#   make clean    清理
#
# 注意：这里不用 $(MAKE) 递归调用，而是写死 `cd firmware && make`。
# 原因是在 Windows 上 $(MAKE) 会展开成带盘符的绝对路径（C:/.../make.exe），
# 交给 /bin/sh 执行时会被当成相对路径，报 No such file or directory。

PY ?= python

all: fw test

fw:
	cd firmware && make

test: fw-test py-test

fw-test:
	cd firmware && make test

py-test:
	$(PY) tests/test_protocol.py
	$(PY) tests/test_state_machine.py

demo:
	$(PY) tools/fake_sender.py --out out/lap.bin --scenario lap
	$(PY) tools/monitor.py --file out/lap.bin --rate 0

clean:
	cd firmware && make clean
	rm -rf out

.PHONY: all fw test fw-test py-test demo clean
