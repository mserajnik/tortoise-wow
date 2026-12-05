-- With the collision of every model the client draws, four spawns stand
-- where a player cannot reach them: inside a model, under a floor, or on a
-- patch of ground that the model encloses, so they cannot leave it either.
-- Each one moves onto the surface a player sees next to its old spot, where
-- the server finds paths to the ground around it.

-- Vile Fin Tidehunter, Valgan's Field, Silverpine Forest: from the small
-- patch inside `Losttreehuts03.m2` to the ground beside the hut.
UPDATE `creature`
SET `position_x` = 895.6,
    `position_y` = 1087.0,
    `position_z` = 33.55
WHERE `guid` = 19054
AND `id` = 1768;

-- Goldpelt Grizzly, Northwind: from the pocket that the trunk of
-- `Redridgetreecanopy03.m2` encloses to open ground north of the tree. Its
-- random movement stays on the ground it can reach, outside the trunk.
UPDATE `creature`
SET `position_x` = -7227.0,
    `position_y` = 411.5,
    `position_z` = 105.76
WHERE `guid` = 2585806
AND `id` = 62124;

-- Rat, Sherwood Quarry, Northwind: from 2.6 yards under the floor of
-- `Prisonhq.wmo` up onto that floor, about two yards into the room.
UPDATE `creature`
SET `position_x` = -6553.1,
    `position_y` = -319.6,
    `position_z` = 228.77
WHERE `guid` = 2589166
AND `id` = 4075;

-- Fallen One Raider, Moro'gai Village, Moonwhisper Coast: from under the
-- deck of `Zangarwalkway03.m2` up onto the deck. The other raider beside it
-- already stands on the ground next to the deck.
UPDATE `creature`
SET `position_x` = 6611.5,
    `position_y` = -6265.7,
    `position_z` = 27.11
WHERE `guid` = 2902644
AND `id` = 63082;
