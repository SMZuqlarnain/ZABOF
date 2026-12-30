# v1.0.0

First tagged research release. The project includes the local module manager, read-only developer API, Isaac Sim warehouse, benchmark runner, recorded pilot traces and an executable comparison of four survey estimators. Run scripts in src. The code license is AGPL-3.0-only.

Reproduce the paper from src with python evaluate_reuse.py and python plot_survey.py. The latter regenerates docs/survey.png for Figure 6 from the first survey. The controller illustration uses synthetic input boxes and is separate from the archived YOLO trials. Third-party images and weights are not included. This release does not validate stopping distance on physical equipment.
