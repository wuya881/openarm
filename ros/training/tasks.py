"""Shared task identifiers and OpenArm metadata for capture and training."""

BASKET = 'basket_place'
SORT = 'sort_items'
POUR = 'pour_water'
TASKS = (BASKET, SORT, POUR)
PROPS = {'banana': 'banana model', 'grapes': 'grape model', 'hamburger': 'hamburger model'}


def task_prompts(task, dual=False):
    if dual:
        return [dict(item, description=item['prompt']) for item in task_prompts(task)]
    if task == BASKET:
        return [{'prompt': 'Put the {} into the basket.'.format(prop),
                 'description': 'Pick up the {} with the right arm and place it into the shared basket.'.format(prop)}
                for prop in PROPS.values()]
    if task == SORT:
        return [{'prompt': 'Sort the {} into its designated bin.'.format(prop),
                 'description': 'Use the right arm to place the {} in the {} bin.'.format(prop, key)}
                for key, prop in PROPS.items()]
    if task == POUR:
        return [{'prompt': 'Pour water into the second cup and present it in front.',
                 'description': 'Return the source cup, then hold the filled cup upright at the handover point.'}]
    raise ValueError('Unknown capture task')
