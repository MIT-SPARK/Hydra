"""Dataset-independent concrete names for the declared semantic vocabulary."""


def object_vocabulary(task, concrete):
    """Keep label IDs fixed while replacing abstract names with concrete nouns."""
    names = task["semantics"]["model"]["text_prompt"]
    ids = task["semantics"]["label_ids"]
    if not concrete:
        return names, ids

    replacements = {
        "cushion": "pillow",
        "lighting": "lamp",
        "tv monitor": "television",
        "chest of drawers": "dresser",
        "shelving": "bookshelf",
        "clothes": "clothing",
        "objects": "small object",
        "board panel": "whiteboard",
        "seating": "seat",
    }
    labels = set(task["labelspace"]["object_labels"])
    pairs = [
        (replacements.get(name, name), label)
        for name, label in zip(names, ids)
        if label in labels
    ]
    return [row[0] for row in pairs], [row[1] for row in pairs]
