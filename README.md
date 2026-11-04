# tesseract_guide

A practical guide to Tesseract (0.35.0) motion planning.

- [tesseract-guide.md](tesseract-guide.md): how a planning request flows through the environment, program, profiles and pipeline, with the planners (OMPL, TrajOpt, Descartes) and their settings.
- [tesseract-guide-pipelines.md](tesseract-guide-pipelines.md): appendix with a diagram of every shipped pipeline and the profiles its planners read.
- [scripts/pipeline_graph.py](scripts/pipeline_graph.py): draws the pipelines of a `task_composer_plugins.yaml` as Mermaid diagrams, e.g. `python3 scripts/pipeline_graph.py task_composer_plugins.yaml --compact --all`.

## About the script

`pipeline_graph.py` reads a `task_composer_plugins.yaml` and prints one Mermaid flowchart per pipeline, each under a `## <PipelineName>` heading.

The 18 diagrams in `tesseract-guide-pipelines.md` were generated this way. The rest of that file (intro, collapsible sections, "Motion planner profiles" lists) is hand-written, so after regenerating, replace only the diagrams.

Run it when the YAML changes: a new Tesseract version, an edited or custom pipeline set, or to inspect a single pipeline. If the YAML has not changed, there is no need to run it.

