#!/bin/bash
# Start de eigen besturingspagina. Stoppen: Ctrl+C. Daarna gaat de robotsoftware weer aan.
cd "$(dirname "$0")" || exit 1
trap 'sudo -n systemctl start Adeept_Robot; echo "Robotsoftware staat weer aan."' EXIT
trap : INT TERM HUP
~/jupyter-env/bin/python3 besturing.py "$@"
