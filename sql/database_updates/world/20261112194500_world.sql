-- The positions and the equipment follow Capybara Paradise, whose map pins
-- carry no height or facing. The heights come from the server's terrain or
-- navigation mesh. Where another NPC stands within 30 yards, the new one faces
-- the nearest, leaving out critters, elites, and training dummies.
DELETE FROM `creature`
WHERE `guid` IN
(
    2591482, 2591483, 2590836, 2583984, 2583971, 2202051, 2584320, 2594000,
    2589689
);

INSERT INTO `creature`
(
    `guid`,
    `id`,
    `id2`,
    `id3`,
    `id4`,
    `map`,
    `position_x`,
    `position_y`,
    `position_z`,
    `orientation`,
    `spawntimesecsmin`,
    `spawntimesecsmax`,
    `wander_distance`,
    `health_percent`,
    `mana_percent`,
    `movement_type`,
    `spawn_flags`,
    `visibility_mod`
)
VALUES
(2591482, 62723, 0, 0, 0, 0, -6517.69, -1188.87, 309.26, 3.12, 300, 300, 0, 100, 100, 0, 0, 0),
(2591483, 62724, 0, 0, 0, 0, 2263.12, -5314.21, 81.80, 4.44, 300, 300, 0, 100, 100, 0, 0, 0),
(2590836, 62680, 0, 0, 0, 1, 2656.10, 426.14, 73.04, 4.83, 300, 300, 0, 100, 100, 0, 0, 0),
(2583984, 62101, 0, 0, 0, 0, 2008.61, 2846.71, 3.08, 3.48, 300, 300, 0, 100, 100, 0, 0, 0),
(2583971, 62098, 0, 0, 0, 1, -8873.68, -6547.57, 14.65, 5.29, 300, 300, 0, 100, 100, 0, 0, 0),
(2202051, 62924, 0, 0, 0, 1, 2895.19, -3258.18, 158.39, 0.00, 300, 300, 0, 100, 100, 0, 0, 0),
(2584320, 60663, 0, 0, 0, 0, -10352.23, -3345.25, 23.07, 0.00, 300, 300, 0, 100, 100, 0, 0, 0),
(2594000, 62948, 0, 0, 0, 1, 3934.06, -6257.21, 3.23, 0.00, 300, 300, 0, 100, 100, 0, 0, 0),
(2589689, 62527, 0, 0, 0, 0, 1571.20, 187.42, -55.05, 0.07, 300, 300, 0, 100, 100, 0, 0, 0);

DELETE FROM `creature_equip_template`
WHERE `entry` IN (62724, 62101);

INSERT INTO `creature_equip_template`
(
    `entry`,
    `equipentry1`,
    `equipentry2`,
    `equipentry3`
)
VALUES
(62724, 60696, 0, 0),
(62101, 0, 0, 2551);
