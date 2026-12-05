-- Three spawns stand on or inside a model that a player sees as scenery: on a
-- platform that no walk leads down from, inside a cage, or inside a table.
-- Each one moves onto the ground next to its old spot.

-- Murloc Forager, Stone Cairn Lake, Elwynn Forest: from the platform of a
-- stilt hut, which it cannot leave, to the ground beside the hut.
UPDATE `creature`
SET `position_x` = -9242.68,
    `position_y` = -1190.24,
    `position_z` = 67.55,
    `orientation` = 1.22
WHERE `guid` = 81279
AND `id` = 46;

-- Bristleback Shaman, Brambleblade Ravine, Mulgore: from inside a cage, where
-- it and a player have no line of sight to each other, to the floor of its
-- tent outside the cage.
UPDATE `creature`
SET `position_x` = -2940.11,
    `position_y` = -1346.69,
    `position_z` = 87.34,
    `orientation` = 1.06
WHERE `guid` = 24918
AND `id` = 2953;

-- Bristleback Shaman, Brambleblade Ravine, Mulgore: from inside a table to the
-- floor of its tent beside the table.
UPDATE `creature`
SET `position_x` = -2910.35,
    `position_y` = -1339.90,
    `position_z` = 87.34,
    `orientation` = 2.70
WHERE `guid` = 24919
AND `id` = 2953;
