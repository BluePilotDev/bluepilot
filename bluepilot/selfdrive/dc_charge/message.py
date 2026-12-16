"""BluePilot: the Float32 fields of dcChargeBP, read from the schema, so the process that fills the message and the
screen that draws it share one list."""
from openpilot.cereal import custom

FLOAT_FIELDS = tuple(name for name, f in custom.DcChargeBP.schema.fields.items() if f.proto.slot.type.which() == "float32")
