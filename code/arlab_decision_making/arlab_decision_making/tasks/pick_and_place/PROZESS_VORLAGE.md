# Prozessvorlage

Vorhandene Aktionen aus `tasks/prototype_actions` importieren; nur für neue,
noch nicht unterstützte Aktionen eigene Behaviours definieren. IDs müssen
eindeutig und über Wiederanläufe stabil sein.

```python
import py_trees
from arlab_knowledge_interfaces.msg import EntityType
from ..prototype_actions.navigate_to import NavigateTo
from ..prototype_actions.localize_entity import LocalizeEntity
from ...resume_conditions import with_action_resume, with_process_resume

PROCESS_ID = "example.process"

def create_process(node=None):
    sequence = py_trees.composites.Sequence(
        name="Example", memory=True, children=[
            with_action_resume(NavigateTo(
                name="Navigate to table", process_id=PROCESS_ID,
                action_id=PROCESS_ID + ".navigate",
                entity_type=EntityType.TABLE, node=node,
            )),
            with_action_resume(LocalizeEntity(
                name="Localize table objects", process_id=PROCESS_ID,
                action_id=PROCESS_ID + ".localize",
                entity_type=EntityType.TABLE, node=node,
            )),
        ],
    )
    return with_process_resume(PROCESS_ID, sequence)
```

Die Prozessfunktion in `tree.py` einbinden und `node` weiterreichen.
`node=None` ist nur für die grafische Darstellung gedacht, nicht zur Ausführung.
