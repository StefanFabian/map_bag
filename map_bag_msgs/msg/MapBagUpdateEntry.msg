# A single update entry within a MapBagUpdate message.
# The type of update: create, delete, resize or value update
int8 type

# If resized, the new size and offset of the old map in the new one.
# For MAP_MERGED these carry the merge placement instead: new_rows/new_cols are the source footprint
# (rows/cols) and row_offset/col_offset are the source's (0,0) cell within the resized target.
int32 new_rows
int32 new_cols
int32 row_offset
int32 col_offset
# The map if type is created, if resized or updated, only relevant fields are valid.
# For MAP_MERGED only map.id is used: it identifies the surviving target map.
Map map

# For MAP_MERGED: the id of the source map that was absorbed into `map` and removed.
string merge_source_id

# For MAP_MERGED: the per-source-cell take-mask, bit-packed row-major over the source footprint
uint8[] merge_mask

# Types
int8 NEW_PUBLISHER=0
int8 MAP_CREATED=1
int8 MAP_DELETED=2
int8 MAP_BAG_CLEARED=3
int8 MAP_CHANGED=10
int8 MAP_MERGED=11
