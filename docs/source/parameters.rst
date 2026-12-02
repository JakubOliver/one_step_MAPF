#########################
 Command-line parameters
#########################

Run ``MAPF map scenario [options]``. Options marked CSP apply to ``--algorithm CSP``.

***************************
 Input and general options
***************************

.. list-table::
    :header-rows: 1
    :widths: 27 24 49

    - - Parameter
      - Default / values
      - Description
    - - ``map``
      - Required
      - Path to the map file.
    - - ``scenario``
      - Required
      - Path to the scenario file.
    - - ``--algorithm``
      - ``PriorityPlanning``; ``CSP``
      - Select the solver.
    - - ``--output``
      - ``agents.csv``
      - Path for the exported agent paths.
    - - ``--validate``
      - Off
      - Validate the resulting paths.
    - - ``--visualize``
      - Off
      - Open the visualizer; requires a build with visualization enabled.
    - - ``-h``, ``--help``
      - —
      - Show command-line help.
    - - ``-v``, ``--version``
      - —
      - Show the program version.

*************
 CSP options
*************

.. list-table::
    :header-rows: 1
    :widths: 27 30 43

    - - Parameter
      - Default / values
      - Description
    - - ``--fitness``
      - ``manhattan``; ``sqrt``, ``squared``, ``piecewise``, ``log``, ``random``,
        ``shortest-path``
      - Cost function for candidate moves. ``shortest-path`` is a compatibility alias
        for linear fitness with shortest-path distance.
    - - ``--distance``
      - ``manhattan``; ``shortest-path``, ``lazy-bfs``, ``lazy-astar``, ``astar``,
        ``lazy-jps``
      - Distance to the goal used by CSP.
    - - ``--heatmap``
      - Off; ``ants``
      - Penalize recently visited positions.
    - - ``--agents-corridor-decision``
      - Off; ``whole-majority``, ``edge-outward``
      - Enable corridor decisions and select how a line chooses its direction.
    - - ``--memory-size``
      - ``0``; non-negative integer
      - Number of recent positions remembered; zero disables memory.
    - - ``--memory-penalty``
      - ``1``; positive integer
      - Cost added for moving to a remembered position.
    - - ``--prevent-immediate-return``
      - Off
      - Forbid returning immediately to the previous position.
    - - ``--replan-stagnation-steps``
      - ``10``; positive integer
      - Recompute distances after this many steps without a new maximum of agents at
        their goals.
    - - ``--replan-all-agents``
      - Off
      - Treat all other agents as obstacles during the distance recomputation.
    - - ``--full-mapf-enabled``
      - Off
      - Enable experimental multi-step local MAPF recovery.
    - - ``--full-mapf-region``
      - ``two-cycles``; ``growing-radius``
      - Select the area given to the multi-step solver.
    - - ``--full-mapf-objective``
      - ``goal``; ``minimize`` (also ``minimaze``)
      - Require all goals, or minimize terminal fitness with strict improvement.
    - - ``--full-mapf-horizon``
      - ``0``; non-negative integer
      - Planning steps; zero selects the goal mode's dynamic horizon or 16 for minimize.

For details on fitness, distance and memory, see :doc:`approaches`. Corridor decisions
and their interaction with the heatmap are described in :doc:`how-it-works`.

*******************************
 JSON configuration and export
*******************************

Instead of specifying the map, scenario and options on the command line, pass one JSON
configuration file:

.. code-block:: sh

    MAPF --parameters experiment.json

For example, ``experiment.json`` can contain:

.. code-block:: json

    {
      "map": "data/example.map",
      "scenario": "data/example.scen",
      "algorithm": "CSP",
      "fitness": "squared",
      "memory-size": 5,
      "validate": true
    }

The ``map`` and ``scenario`` keys are required non-empty strings. All other keys
correspond to the long command-line option names without ``--``; omitted keys use the
command-line defaults listed above. Use JSON booleans for flags, integers for numeric
options, and strings for the remaining options. Unknown keys, invalid types, and invalid
values are errors. ``--parameters`` cannot be combined with map, scenario, or other
configuration options on the command line; use ``--export-parameters`` alongside it if
desired.

To save the complete configuration, including defaults, while starting a run:

.. code-block:: sh

    MAPF map.map scenario.scen --algorithm CSP --export-parameters
    MAPF map.map scenario.scen --algorithm CSP --export-parameters run.json
    MAPF --parameters experiment.json --export-parameters copy.json

Without a file name, the export is written to ``exported-parameters.json``. Place this
form last, because the next non-option token is interpreted as its file name. The export
is written after configuration validation and before loading input or running the
solver. Existing files are never overwritten; write errors stop the run. The export path
must differ from the agent output path. The exported JSON can be loaded with
``--parameters``.
