"""`python -m evals` (and `make evals`): the same run as `python -m evals.run`."""

import sys

from evals.run import main

sys.exit(main())
