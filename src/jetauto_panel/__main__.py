"""python -m jetauto_panel: starts the control panel."""
if __name__ == '__main__':   # the worker processes of the panel import this file, too: without the panel they start quicker
    from jetauto_panel.app import main
    main()
