// Package box3d simulates 3D rigid bodies, joints, collisions and sensors in Go.
// It extends [gataengine's Go port] of [Erin Catto's Box3D].
//
// Start with [DefaultWorldDef] and [CreateWorld]. Add bodies with
// [WorldID.CreateBody], attach shapes and call [WorldID.Step] at a fixed
// interval. If the application positions bodies directly, [WorldID.UpdateSensors]
// reports sensor changes without advancing the simulation.
//
// SPDX-License-Identifier: MIT (upstream Box3D, Copyright (c) 2026 Erin Catto)
//
// [gataengine's Go port]: https://github.com/gataengine/box3d-go
// [Erin Catto's Box3D]: https://github.com/erincatto/box3d
package box3d
