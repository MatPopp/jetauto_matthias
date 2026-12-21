"""python -m jetauto_panel: starts the control panel."""
from jetauto_panel.app import main

if __name__ == '__main__':   # the worker processes of the panel import this file, too
    main()
