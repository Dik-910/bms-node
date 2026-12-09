CC      ?= gcc

# CFLAGS 只放编译选项，头文件路径单独一个变量。
# 命令行覆盖 CFLAGS（例如 CI 的 -Werror 严格重编译）时，include 不会跟着丢，
# 新增目录也只需要改 INC 一处。
CFLAGS  ?= -std=c99 -Wall -Wextra

# FreeRTOS 内核（POSIX 移植）。放在 thirdparty 下不参与业务层编译，
# 只有调度相关的两个文件会 include 它。
RTOS    := thirdparty/freertos
KERNEL  := $(RTOS)/tasks.c $(RTOS)/queue.c $(RTOS)/list.c \
           $(RTOS)/port/port.c $(RTOS)/utils/wait_for_event.c \
           $(RTOS)/memmang/heap_4.c

INC     := -I. -Isrc/bms -Isrc/afe -Isrc/can -Isrc/can/generated \
           -Isrc/net -Isrc/uds -Isrc/app -Isrc/nvm -Isrc/util \
           -I$(RTOS) -I$(RTOS)/include -I$(RTOS)/port

# 编译期宏。**不要写进 CFLAGS**：CI 用命令行 CFLAGS 覆盖，新增的宏会一起丢
# （include 路径也遵循同一规则）。
# FreeRTOS 的 POSIX 移植用了 robust mutex 与 clock_gettime，需要放宽到 GNU 扩展。
# 用空值形式：port.c 自己也 #define _GNU_SOURCE（无值），
# 带值的 -D 会触发 "redefined" 警告，在 -Werror 下直接失败。
DEFS    := -D_GNU_SOURCE=

.PHONY: coverage all test clean sanitize lint

all: node test

BMS_TESTS := test/bms_filter_test test/bms_soc_test test/bms_protect_test \
             test/afe_i2cdev_test \
             test/bms_dtc_test test/afe_test test/bms_persist_test \
             test/bms_soh_test test/bms_balance_test test/bms_contactor_test \
             test/bms_reliability_test

# test 也依赖 node：协议栈编译不过时必须在这里就失败，
# 否则单测只测 bms 几个模块，协议栈的编译错误会一路漏到 CI 的 make node。
test: node $(BMS_TESTS)
	@for t in $(BMS_TESTS); do echo "=== $$t ==="; ./$$t || exit 1; done

test/bms_filter_test: test/bms_filter_test.c src/bms/bms_filter.c
	$(CC) $(CFLAGS) $(INC) $^ -o $@

test/bms_soc_test: test/bms_soc_test.c src/bms/bms_soc.c
	$(CC) $(CFLAGS) $(INC) $^ -o $@

test/bms_protect_test: test/bms_protect_test.c src/bms/bms_protect.c
	$(CC) $(CFLAGS) $(INC) $^ -o $@

# DTC 映射测试要连协议栈的 dtc.c 一起编 —— 它验证的正是「这张表和存储器对得上」
test/bms_dtc_test: test/bms_dtc_test.c src/bms/bms_dtc.c src/uds/dtc.c
	$(CC) $(CFLAGS) $(INC) $^ -o $@

# AFE 测试把驱动和模型编在一起：驱动跑真代码，模型替掉物理总线
test/afe_test: test/afe_test.c src/afe/afe_bq769.c src/afe/afe_sim.c
	$(CC) $(CFLAGS) $(INC) $^ -o $@

# i2c-dev 传输层：Base64 假 ioctl 注入，再用同一份代码跑一遍全栈
test/afe_i2cdev_test: test/afe_i2cdev_test.c src/afe/afe_i2cdev.c \
                      src/afe/afe_bq769.c src/afe/afe_sim.c
	$(CC) $(CFLAGS) $(INC) $^ -o $@

# 持久化测试要用真的参数区实现（文件模拟 Flash）和真故障存储器
test/bms_persist_test: test/bms_persist_test.c src/app/bms_persist.c \
                       src/bms/bms_soc.c src/bms/bms_soh.c src/bms/bms_dtc.c src/uds/dtc.c \
                       src/nvm/nvm_store.c src/nvm/nvm_file.c src/util/crc32.c
	$(CC) $(CFLAGS) $(INC) $^ -o $@

# SOH 只有纯逻辑，和 SOC 一起测（容量学习要拿 SOC 的 OCV 锚点做端点）
test/bms_soh_test: test/bms_soh_test.c src/bms/bms_soh.c src/bms/bms_soc.c
	$(CC) $(CFLAGS) $(INC) $^ -o $@

# 均衡策略是纯函数，不依赖 AFE
test/bms_balance_test: test/bms_balance_test.c src/bms/bms_balance.c
	$(CC) $(CFLAGS) $(INC) $^ -o $@

# 继电器时序也是纯状态机，输入全部由调用方给
test/bms_contactor_test: test/bms_contactor_test.c src/bms/bms_contactor.c
	$(CC) $(CFLAGS) $(INC) $^ -o $@

# 可靠性三件套都是纯逻辑：复位原因靠环境变量模拟，看门狗靠喂时间戳，
# 事件日志是环形缓冲，都不依赖硬件
test/bms_reliability_test: test/bms_reliability_test.c \
                           src/app/bms_reset.c src/app/bms_watchdog.c src/app/bms_event.c
	$(CC) $(CFLAGS) $(INC) $^ -o $@

# AddressSanitizer + UBSan 构建并运行单测。
# 只覆盖内存与未定义行为，不替代功能用例。
sanitize:
	$(MAKE) clean
	$(MAKE) CFLAGS="-std=c99 -Wall -Wextra -fsanitize=address,undefined -fno-omit-frame-pointer -g" test

# ---- 静态分析 ----
#
# 只保留能指向真实缺陷的类别。const 指针、变量作用域这类建议对嵌入式代码
# 噪音太大，统一抑制；越界、未初始化、恒假条件、结构体阴影这类保留。
#
# 必须把 CPPFLAGS / DEFS 一起传进去：功能开关是宏，遗漏宏会让 cppcheck
# 同时看到 #ifdef 的两个分支，报出一批「条件恒真 / 恒假」。
CPPCHECK ?= cppcheck
LINT_FLAGS := --enable=warning,performance,portability,style --std=c99 \
              --inline-suppr --error-exitcode=1 -q \
              --suppress=missingIncludeSystem --suppress=unusedFunction \
              --suppress=constParameterPointer --suppress=constVariablePointer \
              --suppress=constParameterCallback --suppress=constVariable \
              --suppress=variableScope

lint:
	$(CPPCHECK) $(LINT_FLAGS) $(CPPFLAGS) $(DEFS) $(INC) src/ test/

clean:
	$(RM) $(BMS_TESTS) node

# ---- 节点可执行文件 ----
STACK_SRC := src/can/can_driver.c src/can/can_driver_socketcan.c \
             src/can/generated/can_matrix.c src/net/isotp.c src/uds/uds.c \
             src/uds/dtc.c src/util/crc32.c

node: src/app/bms_node.c src/app/bms_persist.c \
      src/app/bms_sched.c src/app/bms_freertos_hooks.c \
      src/app/bms_reset.c src/app/bms_watchdog.c src/app/bms_event.c $(KERNEL) \
      src/bms/bms_filter.c src/bms/bms_soc.c src/bms/bms_soh.c \
      src/bms/bms_protect.c src/bms/bms_dtc.c src/bms/bms_balance.c \
      src/bms/bms_contactor.c \
      src/afe/afe_bq769.c src/afe/afe_sim.c src/afe/afe_i2cdev.c \
      src/nvm/nvm_store.c src/nvm/nvm_file.c $(STACK_SRC)
	$(CC) $(CFLAGS) $(DEFS) $(INC) $^ -o $@ -lpthread

# 覆盖率：重建带 --coverage，跑完用例按源码行求并集（见 tools/coverage.py）
coverage:
	@$(MAKE) clean >/dev/null
	@/usr/bin/python3 -c "import glob, os; [os.remove(p) for p in glob.glob('test/*.gcda') + glob.glob('test/*.gcno')]"
	@$(MAKE) test CFLAGS="$(CFLAGS) --coverage" >/dev/null
	@/usr/bin/python3 tools/coverage.py
