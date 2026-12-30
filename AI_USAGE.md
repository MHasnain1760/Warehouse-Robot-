# AI Usage

## Tool
Claude (Anthropic)

## Representative prompts
- "Give me the steps for the warehouse robot project"
- "I want a grid where I can add obstacles and robots find a new path"
- "I only want Python code"
- "Add more features and make an advanced version"

## Corrections made during development
- The first version had only text output; a visual grid was added.
- A JavaScript interface was replaced with Python (matplotlib, ipywidgets).
- An old timing cell showed wrong "0.0 sec" values.

## Validation
- Ran the notebook in Google Colab.
- Checked robot movement, obstacles and comparison graphs.

## Limitations
- MDP did not perform better than A* in our comparison.
- The baseline is very simple.
