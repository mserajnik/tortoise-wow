-- The positions and the equipment follow Capybara Paradise, whose map pins
-- carry no height or facing. The heights come from the server's terrain or
-- navigation mesh. Where another NPC stands within 30 yards, the new one faces
-- the nearest, leaving out critters, elites, and training dummies.
DELETE FROM `creature`
WHERE `guid` IN (2596513, 2596512, 2597375, 2588830, 2595911);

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
(2596513, 63161, 0, 0, 0, 0, -4600.07, -1107.12, 505.41, 3.45, 300, 300, 0, 100, 100, 0, 0, 0),
(2596512, 63162, 0, 0, 0, 0, -4598.10, -1124.85, 502.55, 4.18, 300, 300, 0, 100, 100, 0, 0, 0),
(2597375, 63197, 0, 0, 0, 0, -8989.11, 1030.70, 101.78, 1.54, 300, 300, 0, 100, 100, 0, 0, 0),
(2588830, 65147, 0, 0, 0, 813, -2786.11, 1255.85, 41.30, 2.83, 300, 300, 0, 100, 100, 0, 0, 0),
(2595911, 63050, 0, 0, 0, 813, -2602.04, 1096.47, 62.21, 6.07, 300, 300, 0, 100, 100, 0, 0, 0);

DELETE FROM `creature_equip_template`
WHERE `entry` IN (63161, 63162, 63197);

INSERT INTO `creature_equip_template`
(
    `entry`,
    `equipentry1`,
    `equipentry2`,
    `equipentry3`
)
VALUES
(63161, 0, 13353, 0),
(63162, 0, 20069, 0),
(63197, 13937, 0, 0);
