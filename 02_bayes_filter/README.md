# 02 · Bayes filter

Understand predict and correct: the idea behind every filter in this course.

[← 01](../01_homogeneous_coordinates/README.md) · [🗺 Roadmap](../README.md) · 03 →

## 1. Study

- [ ] Watch lecture 3 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam03-bayes-filter-short.pdf)
- [ ] [Sheet 2](1_study/sheet02.pdf)
- [ ] [Probability rules](1_study/probability-rules.pdf)

## 2. Solve by hand

**📖 [Solutions 02](2_solutions/solutions02.md)**: questions, drawings and answers.

- [ ] Sheet 2: the painting robot. Justify your prior
- [ ] Derive the Bayes filter from Bayes' rule, naming each assumption

## 3. Code

- [x] [My first pass](3_code/README.md) in plain Python (May 2026). Scripts 1 to 6 are correct. The noise in script 7 was a guess, and the project fixes it

## 4. Build

![My robot drives the corridor; its belief is drawn right under it](4_project/images/corridor.gif)

**🤖 Project guide: [project02.md](4_project/project02.md)** · [finished version](4_project/ws02_solution/src/my_robot)

🧭 Build it by hand: [which files to write, in which order](4_project/project02.md#build-it-by-hand-which-files-in-which-order) (arrow chart)

🧠 Need to know: [how the side sensor's 5 beams become "door"](4_project/project02.md#where-do-the-measurements-come-from) (animation)

🧠 Need to know: [slide 10 (predict and correct), line by line in `bayes.py`](4_project/project02.md#step-3-write-the-bayes-filter)

- [ ] Copy the robot (step 1)
- [ ] Write `motion_model.py` and see the banana (steps 2 and 3)
- [ ] Write `bayes.py` and pass the tests (step 3)
- [ ] Find the robot in the corridor (step 4)
- [ ] Record a rosbag (step 5)

## Done when

- [ ] I can explain predict and correct without notes
- [ ] I have a rosbag with noisy odometry and the true pose
