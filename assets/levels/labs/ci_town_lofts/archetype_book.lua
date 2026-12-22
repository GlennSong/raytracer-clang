-- CI TOWN WITH BRICK LOFTS (ADR-0764): the town's own building mix (scripts/archetype_book.lua.example says how a book
-- works). The architect's commercial table with 8 lots in 100 a brick loft (ADR-0761), taken from the brick shops and the
-- plain loft blocks. The other districts keep the architect's own tables.
archetype_book = {
  commercial = {
    {"pocket_park", 3}, {"plaza", 2}, {"brick_shop", 10}, {"courtyard_block", 4}, {"mixed_use", 14},
    {"office_midrise", 6}, {"podium_tower", 2}, {"condo_tower", 10},
    {"terrace_condo", 6}, {"loft_block", 3}, {"brick_loft", 8}, {"hotel", 4}, {"bank", 3},
    {"cinema", 3}, {"strip_mall", 3}, {"supermarket", 4}, {"office_park", 2},
    {"pagoda_tower", 2}, {"civic_midtown", 3}, {"walkup_homes", 8},
  },
}
