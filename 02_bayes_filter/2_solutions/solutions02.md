# Solutions 02 · Bayes filter

Questions and reference solutions for step 02. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

**By hand:** [Painting robot](#sheet-2-the-painting-robot) · [Derivation](#where-the-bayes-filter-comes-from)

**Code:** [Check it in Python](#check-it-in-python)

## Sheet 2: the painting robot

**Question:** The robot paints an object, then its sensor says "colored". How likely is it that the object is still blank? Choose a prior and justify it.

**Answer:** About **1.5%** (0.0148), with a 50/50 prior, because I know nothing about the object at the start.

### The setup

![The robot arm, the object and the sensor](q1a_the_setup.png)

### Predict: the robot paints

![Handwritten prior and prediction](q1b_predict.png)

### Correct: the sensor says colored

![Handwritten correction](q1c_correct.png)

## Where the Bayes filter comes from

**Question:** Derive the Bayes filter from Bayes' rule, and name each assumption.

**Answer:** It needs one kind of assumption, the **Markov assumption**, used three times (steps 2, 4 and 5). The other steps are plain probability rules.

![Handwritten derivation](q2_bayes_filter_derivation.png)

In words: if I know where the robot is now, its past tells me nothing new.

This is not always true. A person walking in front of the sensor spoils several readings in a row, and the filter doesn't know that.

## Check it in Python

This is the painting robot in four lines. The order is `[blank, colored]`.

```bash
python3 -c "
import numpy as np
belief = np.array([0.5, 0.5])                        # prior
belief = np.array([[0.1, 0.0], [0.9, 1.0]]) @ belief # predict: paint
belief = np.array([0.2, 0.7]) * belief               # correct: z = colored
print(belief / belief.sum())"
```

**Expect:** `[0.01481481 0.98518519]`

The [project](../4_project/project02.md) uses the same two steps. The robot only has 201 possible places instead of 2 possible colors.
