# Phase 5 step 1: ngspice rail model -> results/ripple.json
ripple:
	bash -c 'source ../scripts/env.sh && python3 run_rail.py'

# Phase 5 check: rerun ngspice into a temp file, compare with the committed ripple.json
check:
	bash -c 'set -e; source ../scripts/env.sh; t=$$(mktemp --suffix=.json); trap "rm -f $$t" EXIT; \
	  python3 run_rail.py --out $$t; python3 check_ripple.py $$t'

.PHONY: ripple check
