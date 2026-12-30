# 从主仓库根目录运行，构建目录必须在 .phase2 下。
# TMPDIR="$PWD/.phase2" make -f src/librpitx/tests/offline.mk -j4
build := $(abspath .phase2/pi-build)
lib := $(abspath src/librpitx/src)
export TMPDIR := $(build)

.PHONY: check
check:
	mkdir -p $(build)
	ln -sfn $(lib) $(build)/librpitx
	$(MAKE) -C $(build) -f $(lib)/Makefile 'SRCCC=$(notdir $(wildcard $(lib)/*.c))' 'SRCXX=$(notdir $(wildcard $(lib)/*.cpp))' --eval='vpath %.cpp $(lib)' --eval='vpath %.c $(lib)' all
	$(CXX) -std=c++11 -O2 -Wall -I$(build) src/tune.cpp $(build)/librpitx.a -lm -lrt -lpthread -o $(build)/tune
	$(CXX) -std=c++11 -O2 -Wall -I$(build) src/librpitx/tests/rp1plan.cpp $(build)/librpitx.a -lm -lrt -lpthread -o $(build)/rp1plan
	$(build)/rp1plan
