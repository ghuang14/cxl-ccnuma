# make: checks pipm-base.m with rumur (https://github.com/Smattr/rumur). Every violation ends with a counterexample and an error.
# make SIZES=4x1: another number of hosts x lines. More than one line is needed to check the revocation of a page.
SIZES ?= 3x1 2x2

check: $(SIZES)

$(SIZES):
	mkdir -p bin
	sed 's/HOSTS: [0-9]*;/HOSTS: $(word 1,$(subst x, ,$@));/; s/LINES: [0-9]*;/LINES: $(word 2,$(subst x, ,$@));/' pipm-base.m > bin/$@.m
	rumur --deadlock-detection stuck --output bin/$@.c bin/$@.m
	$(CC) -O3 -march=native -w -o bin/$@ bin/$@.c -lpthread
	bin/$@

.PHONY: check $(SIZES)
