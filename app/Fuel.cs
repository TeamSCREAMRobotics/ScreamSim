using System;
using System.Collections.Generic;
using System.Linq;
using Godot;
using ScreamSim.Core.Game;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Model;
using ScreamSim.Core.Sim;
using ScreamSim.Core.Swerve;

namespace ScreamSim.App;

/// <summary>
/// Game pieces. Every fuel on the field is a rigid ball in the physics engine: it rolls, bounces,
/// gets shoved by the robot and piles up. It stays a ball inside the robot too: it rests on the
/// hopper floor, leans on the walls, is carried by the floor rollers and is thrown by whichever
/// shooter's feeder it reaches. Only two short trips are not left to the physics engine, because
/// they happen inside mechanisms too fine to model: floor to hopper through the intake, and
/// feeder to exit through the shooter. The ball is carried along those and let go at the far end.
/// </summary>
public partial class Main
{
    // Who collides with whom. The robot's box meets structures and fuel but not the ground (its
    // wheels do that); fuel meets everything.
    private const uint LayerStructure = 1, LayerGround = 2, LayerRobot = 4, LayerFuel = 8;

    /// <summary>One fuel and what the robot is doing with it.</summary>
    private sealed class Piece
    {
        public required RigidBody3D Body;
        public required CollisionShape3D Shape;
        /// <summary>Squeezed in among the others inside the robot, and how long since it last was, seconds.</summary>
        public bool Packed;
        public double Loose;
        /// <summary>Centre in the robot frame, refreshed each tick for pieces near the robot.</summary>
        public Vec3 Rel;
        public bool Near, Held, Airborne;
        /// <summary>Held pieces a shot is passing without touching, until it is clear of the robot.</summary>
        public readonly List<RigidBody3D> Passing = [];
        /// <summary>0 free, 1 being carried through the intake, 2 through a shooter.</summary>
        public int Transit;
        public int Shooter;
        public double T, Duration, Across;
        public Vec3 From, To, EndVelocity, EndSpin;
        /// <summary>Seconds left during which a piece just thrown passes through the robot rather than clipping it.</summary>
        public double Clear;
        /// <summary>Where it was when it last moved any distance, and how long it has stayed there, seconds.</summary>
        public Vector3 RestAt;
        public double RestFor;
        // In a shared match (Pieces.cs)
        /// <summary>The same number on every computer in a match.</summary>
        public uint Id;
        /// <summary>This computer simulates it. Always true outside a shared match.</summary>
        public bool Mine = true;
        /// <summary>Made here: this computer's until the host has heard of it, by this time.</summary>
        public double ClaimUntil = double.NegativeInfinity;
        /// <summary>It left the field. Kept, out of sight, so the others can be told.</summary>
        public bool Gone;
        /// <summary>Inside another computer's robot: drawn where that computer says, touching nothing.</summary>
        public bool RemoteCarried;
        public ScreamSim.Core.Shared.PieceState Net;
        public double NetAt = double.NegativeInfinity, PassProxiesUntil;
        public bool NetNew;
    }

    private readonly List<Piece> _fuel = [];
    private readonly Dictionary<string, RigidBody3D> _mechColliders = [];
    /// <summary>Hinged collider bodies: the joint that holds each to the chassis and its axis in the chassis's own frame.</summary>
    private readonly Dictionary<string, (HingeJoint3D Joint, Vector3 Axis, float Sign)> _hinges = [];
    /// <summary>Sliding collider bodies: the joint and its axis in the chassis's own frame.</summary>
    private readonly Dictionary<string, (Generic6DofJoint3D Joint, Vector3 Axis)> _slides = [];
    /// <summary>Shapes that move on the body that carries them: which body they belong to, what carries it, and the box in the body's frame.</summary>
    private readonly List<(CollisionShape3D Node, string Body, string? Carrier, Pose InBody)> _movingShapes = [];
    /// <summary>Most force a linear mechanism can put through its colliders, N: about what a geared-down motor at its current limit gives.</summary>
    private const float MechanismForce = 1800;
    /// <summary>Most torque a mechanism can put through its hopper walls, N m: about what a geared-down motor at its current limit gives.</summary>
    private const float MechanismTorque = 60;
    /// <summary>How much smaller than the ball its solid core is. Foam gives: a ball squeezes through a gap this much narrower than itself.</summary>
    private const float FuelSquish = 0.06f;
    /// <summary>The same for a ball packed in the robot with others pressing on it and rollers pulling at it: foam gives a good deal more there, and that is what lets a full hopper flow instead of locking into arches.</summary>
    private const float PackedSquish = 0.14f;
    /// <summary>How hard an intake that has nowhere to put a ball shoves the ones in its way, N.</summary>
    private const float IntakePush = 14;
    private readonly Dictionary<string, double> _colliderJoints = [];
    private readonly Random _fuelRandom = new(2026);
    private FuelHandler _fuelHandler = null!;
    private Node3D _fuelRoot = null!;
    private SphereMesh _fuelMesh = null!;
    private SphereShape3D _fuelShape = null!, _packedShape = null!;
    private StandardMaterial3D _fuelMaterial = null!;
    private PhysicsMaterial _fuelPhysics = null!, _packedPhysics = null!;
    private int _blueScore, _redScore;
    /// <summary>Rolling resistance of fuel on carpet, as a fraction of its weight.</summary>
    private const double RollingResistance = 0.05;
    /// <summary>Speed, m/s, below which carpet starts to hold a ball, and how hard at a standstill (1/s).</summary>
    private const double SettleSpeed = 0.5, SettleRate = 4.0;

    private void BuildFuel()
    {
        _fuelHandler = new FuelHandler(_config, _session);
        _fuelRoot = new Node3D { Name = "Fuel" };
        AddChild(_fuelRoot);
        float radius = (float)((_field?.FuelDiameterM ?? 0.15) / 2);
        _fuelMesh = new SphereMesh { Radius = radius, Height = radius * 2, RadialSegments = 16, Rings = 8 };
        _fuelShape = new SphereShape3D { Radius = radius * (1 - FuelSquish) };
        _fuelMaterial = new StandardMaterial3D { AlbedoColor = new Color(0.96f, 0.78f, 0.08f), Roughness = 0.95f };
        _fuelPhysics = new PhysicsMaterial { Friction = 0.8f, Bounce = 0.65f };
        _packedShape = new SphereShape3D { Radius = radius * (1 - PackedSquish) };
        // Squeezed foam gets past its neighbours by giving way, which rigid balls can only do with less friction, and it does not bounce.
        _packedPhysics = new PhysicsMaterial { Friction = 0.2f, Bounce = 0.1f };
        _hostStaged = true;
        StageFuel();
        _hostStaged = false;
    }

    /// <summary>
    /// The solid parts of the robot above its frame, from robot.json: what fuel rests on and
    /// bounces off, and what meets the field. Those fixed to the chassis are shapes of the chassis
    /// body. A mechanism joined to the chassis is a body of its own, held by a hinge or a slide and
    /// driven toward the mechanism's position with limited force, so what it pushes on pushes back
    /// on the robot: fuel it cannot move stops it, and a climber that pulls down on a rung lifts
    /// the robot. A part carried by something else (a hook on the climber) is a shape of whatever
    /// carries it, moved as its joint moves.
    /// </summary>
    private void BuildRobotColliders()
    {
        // Polycarbonate walls take more out of a bounce than carpet does.
        var material = new PhysicsMaterial { Friction = 0.4f, Bounce = 0.3f, Absorbent = true };
        UpdateColliderJoints();
        // The widest solid block fixed to the chassis is the frame and bumpers; its top is where the bumpers end.
        if (AllColliders().Where(c => c.Body.Length == 0 || c.Body == RobotModel.ChassisName).MaxBy(c => c.SizeM[0] * c.SizeM[1]) is { } slab)
            _bumperTopM = slab.CenterM[2] + slab.SizeM[2] / 2 + 0.01;
        foreach (var c in AllColliders())
        {
            var box = c.PoseAtZero();
            // Godot's axes for the body are x forward, y up, z right.
            var shape = new BoxShape3D { Size = new Vector3((float)c.SizeM[0], (float)c.SizeM[2], (float)c.SizeM[1]) };
            string name = c.Name.Replace(' ', '_');
            if (c.Body.Length == 0 || c.Body == RobotModel.ChassisName || _model == null || _model.Bodies.All(b => b.Name != c.Body))
            {
                if (c.Body.Length > 0 && c.Body != RobotModel.ChassisName) GD.PushWarning($"Collider '{c.Name}': no body '{c.Body}' in the model; fixed to the chassis.");
                _chassis.AddChild(new CollisionShape3D { Name = name, Shape = shape, Transform = ToGodot(box) });
                AddLowPart(box, c.SizeM[0], c.SizeM[1], c.SizeM[2]);
                continue;
            }
            string? carrier = CarrierOf(c.Body);
            PhysicsBody3D parent = carrier == null ? _chassis : CarrierBody(carrier, material);
            var inBody = _model.ZeroPoseInChassis(c.Body).Inverse() * box;
            var node = new CollisionShape3D { Name = name, Shape = shape, Transform = ToGodot(RelativePose(c.Body, carrier) * inBody) };
            parent.AddChild(node);
            _shapeBody[node.GetInstanceId()] = c.Body;
            if (c.Body != carrier) _movingShapes.Add((node, c.Body, carrier, inBody));
        }
    }

    /// <summary>
    /// The solid parts fixed to the chassis that reach too near the floor for a piece to pass under:
    /// the frame and bumpers. Each as the pose that takes a robot-frame point into the box's own
    /// frame and back, its half length and width, and the height of its top.
    /// </summary>
    private readonly List<(Pose ToBox, Pose FromBox, double Hx, double Hy, double Top)> _lowParts = [];

    private void AddLowPart(Pose box, double sizeX, double sizeY, double sizeZ)
    {
        double diameter = _field?.FuelDiameterM ?? 0.15;
        if (box.T.Z - sizeZ / 2 < diameter * 0.9) _lowParts.Add((box.Inverse(), box, sizeX / 2, sizeY / 2, box.T.Z + sizeZ / 2));
    }

    /// <summary>How far outside a low part a point is, seen from above; negative when it is over the part.</summary>
    private static double OutsideLowPart((Pose ToBox, Pose FromBox, double Hx, double Hy, double Top) part, Vec3 point)
    {
        var l = part.ToBox.Apply(point);
        double ex = Math.Abs(l.X) - part.Hx, ey = Math.Abs(l.Y) - part.Hy;
        return ex <= 0 && ey <= 0 ? Math.Max(ex, ey) : Math.Sqrt(Math.Max(ex, 0) * Math.Max(ex, 0) + Math.Max(ey, 0) * Math.Max(ey, 0));
    }

    /// <summary>
    /// A piece on the floor cannot be under the frame: there is no room. The physics engine alone
    /// lets it happen. The frame is a box that stops short of the floor, so a piece pressed hard
    /// against its lower edge, or one the robot's nose has lifted over, is squeezed down and under,
    /// and then holds the robot up. So the frame's sides are treated as reaching the floor: a piece
    /// that low is kept beside the frame, pushed along as the robot moves, and the robot feels the push.
    /// </summary>
    private void KeepFromUnderFrame(Piece piece, BodyState body, double mass)
    {
        var p = piece.Rel;
        double radius = piece.Packed ? _packedShape.Radius : _fuelShape.Radius;
        // Only pieces down where the frame is: not one the robot hangs above, nor one resting on top of it.
        if (p.Z + radius < -0.01 || p.Z > radius * 2.2) return;
        // The engine's own contact holds a piece off a face it touches squarely; this takes over a little further in.
        double reach = radius - 0.005;
        Vec3? to = null;
        double least = double.MaxValue;
        bool clear = false;
        void Try(Vec3 spot)
        {
            double move = (spot - p).Length;
            bool free = true;
            foreach (var other in _lowParts)
                if (spot.Z <= other.Top && OutsideLowPart(other, spot) < reach - 1e-4) { free = false; break; }
            // A spot clear of every part beats a nearer one that is inside the next part along.
            if ((free && !clear) || (free == clear && move < least)) { to = spot; least = move; clear = free; }
        }
        foreach (var part in _lowParts)
        {
            if (p.Z > part.Top) continue;
            var l = part.ToBox.Apply(p);
            double ex = Math.Abs(l.X) - part.Hx, ey = Math.Abs(l.Y) - part.Hy;
            if (ex >= reach || ey >= reach) continue;
            if (ex <= 0 && ey <= 0)
            {
                // Right under it: out through any of the four sides.
                Try(part.FromBox.Apply(new Vec3(part.Hx + reach, l.Y, l.Z)));
                Try(part.FromBox.Apply(new Vec3(-part.Hx - reach, l.Y, l.Z)));
                Try(part.FromBox.Apply(new Vec3(l.X, part.Hy + reach, l.Z)));
                Try(part.FromBox.Apply(new Vec3(l.X, -part.Hy - reach, l.Z)));
                continue;
            }
            double dx = Math.Max(ex, 0) * Math.Sign(l.X), dy = Math.Max(ey, 0) * Math.Sign(l.Y), d = Math.Sqrt(dx * dx + dy * dy);
            if (d >= reach) continue;
            // Part way under an edge or a corner: straight back out.
            Try(part.FromBox.Apply(new Vec3(l.X + dx / d * (reach - d), l.Y + dy / d * (reach - d), l.Z)));
        }
        if (to is not { } target || least < 1e-6) return;

        var ball = piece.Body;
        var push = body.Rotation * (target - p);
        var away = push.Normalized();
        var at = ToField(ball.GlobalPosition);
        ball.Sleeping = false;
        ball.GlobalPosition += FromField(push);
        // It leaves at least as fast as the frame is coming, and takes that much momentum off the robot.
        double closing = (ToField(ball.LinearVelocity) - body.VelocityAt(at)).Dot(away);
        if (closing < 0)
        {
            var gained = FromField(away * -closing);
            ball.LinearVelocity += gained;
            _chassis.ApplyImpulse(-gained * (float)mass, FromField(at - body.Position));
        }
        _keptOut++;
    }
    private int _keptOut;

    /// <summary>What the importer found solid in the CAD, and what robot.json adds by hand.</summary>
    private IEnumerable<ColliderConfig> AllColliders() =>
        _config.Collision.FromCad && _model != null ? _model.Colliders.Concat(_config.Colliders) : _config.Colliders;

    /// <summary>The mechanism body that carries this one and has a physics body of its own, or null when the chassis carries it.</summary>
    private string? CarrierOf(string body)
    {
        for (var b = _model!.GetBody(body); b.Parent != null; b = _model.GetBody(b.Parent))
            if (b.Parent == RobotModel.ChassisName && b.JointType != BodyJointType.Fixed && _session.Mechanisms.Any(m => m.Body == b.Name))
                return b.Name;
        return null;
    }

    /// <summary>Where a body sits relative to what carries it, at the present joint positions.</summary>
    private Pose RelativePose(string body, string? carrier)
    {
        var pose = _model!.PoseInChassis(body, _colliderJoints);
        return carrier == null ? pose : _model.PoseInChassis(carrier, _colliderJoints).Inverse() * pose;
    }

    private RigidBody3D CarrierBody(string name, PhysicsMaterial material)
    {
        if (_mechColliders.TryGetValue(name, out var existing)) return existing;
        var part = _model!.GetBody(name);
        float mass = (float)(_config.Mechanisms.FirstOrDefault(m => m.Name == name)?.MovingMassKg ?? 3.0);
        var zero = _model.ZeroPoseInChassis(name);
        var body = new RigidBody3D
        {
            Name = name + "Colliders",
            Mass = mass,
            CollisionLayer = LayerRobot,
            CollisionMask = LayerFuel | LayerStructure,
            CanSleep = false,
            LinearDampMode = RigidBody3D.DampMode.Replace,
            AngularDampMode = RigidBody3D.DampMode.Replace,
            PhysicsMaterialOverride = material,
            Transform = _chassis.GlobalTransform * ToGodot(_model.PoseInChassis(name, _colliderJoints)),
        };
        AddChild(body);
        _chassis.Mass -= mass;
        var axis = ToGodot(zero.Rotate(part.Axis)).Normalized();
        var side = axis.Cross(Mathf.Abs(axis.Y) < 0.9f ? Vector3.Up : Vector3.Right).Normalized();
        if (part.JointType == BodyJointType.Revolute)
        {
            var joint = new HingeJoint3D { Name = name + "Hinge", Transform = new Transform3D(new Basis(side, axis.Cross(side), axis), ToGodot(zero.T)) };
            _chassis.AddChild(joint);
            joint.NodeA = joint.GetPathTo(_chassis);
            joint.NodeB = joint.GetPathTo(body);
            joint.SetFlag(HingeJoint3D.Flag.EnableMotor, true);
            joint.SetParam(HingeJoint3D.Param.MotorMaxImpulse, MechanismTorque / Engine.PhysicsTicksPerSecond);
            _hinges[name] = (joint, axis, HingeSign);
        }
        else
        {
            // A slide along the joint's axis (the joint's own x), everything else locked.
            var joint = new Generic6DofJoint3D { Name = name + "Slide", Transform = new Transform3D(new Basis(axis, side, axis.Cross(side)), ToGodot(zero.T)) };
            _chassis.AddChild(joint);
            joint.NodeA = joint.GetPathTo(_chassis);
            joint.NodeB = joint.GetPathTo(body);
            float reach = (float)Math.Max(Math.Abs(part.Lower), Math.Abs(part.Upper)) + 0.05f;
            joint.SetFlagX(Generic6DofJoint3D.Flag.EnableLinearLimit, true);
            joint.SetParamX(Generic6DofJoint3D.Param.LinearLowerLimit, -reach);
            joint.SetParamX(Generic6DofJoint3D.Param.LinearUpperLimit, reach);
            joint.SetFlagX(Generic6DofJoint3D.Flag.EnableLinearMotor, true);
            joint.SetParamX(Generic6DofJoint3D.Param.LinearMotorForceLimit, MechanismForce);
            _slides[name] = (joint, axis);
        }
        _mechColliders[name] = body;
        return body;
    }

    /// <summary>Where every moving part is: mechanisms from their motors, passive parts from the mechanism that positions them.</summary>
    private void UpdateColliderJoints()
    {
        foreach (var m in _session.Mechanisms) _colliderJoints[m.Body] = m.Joint.Position;
        foreach (var p in _config.Passives)
        {
            if (_session.Mechanisms.FirstOrDefault(m => m.Name == p.Follows) is not { } mech) continue;
            // A hook that is carrying the robot is trapped on its rung and cannot fold.
            if (HookLoad > 0.15 && _colliderJoints.ContainsKey(p.Name)) continue;
            _colliderJoints[p.Name] = p.PositionAt(mech.Joint.Position);
        }
    }

    /// <summary>Share of the robot's weight that is not on its wheels: what its hooks are carrying when it hangs.</summary>
    private double HookLoad => Math.Clamp(1 - _contact.Loads.Sum() / (_config.Chassis.MassKg * 9.80665), 0, 1);

    /// <summary>
    /// A climber that is holding the robot up feels the robot's weight. A linear mechanism whose
    /// hooks are out carries whatever share of the weight the wheels are not.
    /// </summary>
    private void LoadClimbers()
    {
        if (_model == null) return;
        double weight = _config.Chassis.MassKg * 9.80665 * HookLoad;
        foreach (var m in _session.Mechanisms)
        {
            m.ExternalForce = 0;
            var part = _model.GetBody(m.Body);
            if (part.JointType != BodyJointType.Prismatic) continue;
            bool hooked = _config.Passives.Any(p => p.Follows == m.Name && p.Points.Length > 0 &&
                Math.Abs(_colliderJoints.GetValueOrDefault(p.Name) - p.PositionAt(m.ZeroPosition)) > 0.5 * p.Points.Max(q => Math.Abs(q[1] - p.PositionAt(m.ZeroPosition))));
            if (!hooked) continue;
            // The rung holds the hooks still, so the weight drags the carriage up out of the robot.
            double up = _model.ZeroPoseInChassis(m.Body).Rotate(part.Axis).Z;
            m.ExternalForce = weight * Math.Sign(up);
        }
    }

    /// <summary>Drive the mechanism-mounted colliders toward their joints and move the parts they carry.</summary>
    private void MoveRobotColliders(double delta, bool snap = false)
    {
        if (_model == null) return;
        UpdateColliderJoints();
        var now = _chassis.GlobalTransform;
        foreach (var (name, body) in _mechColliders)
        {
            var want = ToGodot(_model.PoseInChassis(name, _colliderJoints));
            if (snap)
            {
                body.GlobalTransform = now * want;
                body.LinearVelocity = _chassis.LinearVelocity;
                body.AngularVelocity = _chassis.AngularVelocity;
                continue;
            }
            var at = now.AffineInverse() * body.GlobalTransform;
            if (_hinges.TryGetValue(name, out var hinge))
            {
                // Turn toward the mechanism's angle; the joint's torque limit decides whether it gets there.
                var error = (want.Basis * at.Basis.Inverse()).GetRotationQuaternion();
                float angle = Mathf.Wrap(error.GetAngle(), -Mathf.Pi, Mathf.Pi) * error.GetAxis().Dot(hinge.Axis);
                _hingeError = angle;
                hinge.Joint.SetParam(HingeJoint3D.Param.MotorTargetVelocity, hinge.Sign * Mathf.Clamp(angle * 30, -10, 10));
            }
            else if (_slides.TryGetValue(name, out var slide))
            {
                float error = (want.Origin - at.Origin).Dot(slide.Axis);
                _slideError = error;
                slide.Joint.SetParamX(Generic6DofJoint3D.Param.LinearMotorTargetVelocity, SlideSign * Mathf.Clamp(error * 30, -3, 3));
            }
        }
        foreach (var (node, body, carrier, inBody) in _movingShapes)
        {
            var t = ToGodot(RelativePose(body, carrier) * inBody);
            if (!t.IsEqualApprox(node.Transform)) node.Transform = t;
        }
    }

    private const float HingeSign = -1; // Godot turns body B against the joint axis for a positive motor speed
    private const float SlideSign = 1;
    private float _hingeError, _slideError;

    /// <summary>The robot was picked up and put down somewhere else: what it carries goes with it.</summary>
    private void CarryFuel(Transform3D before, Transform3D after)
    {
        var move = after * before.AffineInverse();
        foreach (var piece in _fuel)
        {
            if (!piece.Held && piece.Transit == 0) continue;
            piece.Body.GlobalPosition = move * piece.Body.GlobalPosition;
            piece.Body.LinearVelocity = Vector3.Zero;
            piece.Body.AngularVelocity = Vector3.Zero;
        }
        MoveRobotColliders(0, snap: true);
    }

    /// <summary>Check for --demo=roll: send one ball across open carpet at 3 m/s and report how far it gets.</summary>
    private void RollTest()
    {
        if (_rollBall == null && _elapsed > 1)
        {
            AddFuel(FieldToGodot(2.5, 1.0, (_field?.FuelDiameterM ?? 0.15) / 2), FromField(new Vec3(0, 3, 0)));
            _rollBall = _fuel[^1].Body;
            AddFuel(FieldToGodot(3.5, 1.5, 1.0 + (_field?.FuelDiameterM ?? 0.15) / 2), Vector3.Zero);
            _dropBall = _fuel[^1].Body;
            // And one fired hard into the staged pile, to see how long the pile takes to come to rest.
            for (int k = 0; k < 30; k++)
                AddFuel(FieldToGodot(6.0 - 0.2 * (k % 3), 2.0 + 0.16 * (k / 3) * 2.4, (_field?.FuelDiameterM ?? 0.15) / 2), FromField(new Vec3(5, 0, 0)));
        }
        // A long shot as the shooter throws it, once with its backspin and once without: where each lands and where it ends up.
        if (_spinBalls == null && _elapsed > 1 && _config.Shooters.Count > 0)
        {
            var s = _config.Shooters[0];
            double d = _field?.FuelDiameterM ?? 0.15, speed = s.Efficiency * 48.5 * 2 * Math.PI * s.WheelRadiusM, a = s.LaunchAngleDeg * Math.PI / 180;
            _spinBalls = new RigidBody3D[2];
            for (int k = 0; k < 2; k++)
            {
                _spinBalls[k] = AddFuel(FieldToGodot(14.0 + 0.6 * k, 1.5, s.ExitM[2]), FromField(new Vec3(0, speed * Math.Cos(a), speed * Math.Sin(a)))).Body;
                if (k == 0) _spinBalls[k].AngularVelocity = FromField(new Vec3(1, 0, 0) * (s.SpinRatio * speed / (d / 2)));
            }
        }
        for (int k = 0; _spinBalls != null && k < 2; k++)
        {
            var at = ToField(_spinBalls[k].GlobalPosition);
            if (_spinLanded[k] == 0 && _elapsed > 1.3 && at.Z < 0.09) { _spinLanded[k] = at.Y - 1.5; _spinFurthest[k] = _spinLanded[k]; }
            if (_spinLanded[k] != 0) _spinFurthest[k] = Math.Max(_spinFurthest[k], at.Y - 1.5);
            if (_spinLanded[k] != 0 && !_spinDone[k] && _spinBalls[k].LinearVelocity.Length() < 0.01f)
            {
                _spinDone[k] = true;
                GD.Print($"SPIN: {(k == 0 ? "with backspin" : "without spin")} the shot landed at {_spinLanded[k]:F2} m, got as far as {_spinFurthest[k]:F2} m and stopped at {at.Y - 1.5:F2} m");
            }
        }
        if (_elapsed > 1.5 && !_pileDone && (int)(_elapsed * 2) != (int)((_elapsed - 1.0 / 240) * 2))
        {
            int moving = _fuel.Count(p => !p.Held && !p.Body.Sleeping && p.Body.LinearVelocity.Length() > 0.02f);
            GD.Print($"PILE: t={_elapsed - 1:F1} s, {moving} balls moving");
            if (moving == 0) _pileDone = true;
        }
        if (_dropBall != null && _dropPhase < 3)
        {
            // Fall, first bounce, top of the rebound.
            double height = ToField(_dropBall.GlobalPosition).Z - (_field?.FuelDiameterM ?? 0.15) / 2, vz = _dropBall.LinearVelocity.Y;
            if (_dropPhase == 0 && vz < -1) _dropPhase = 1;
            else if (_dropPhase == 1 && vz > 0.5) _dropPhase = 2;
            else if (_dropPhase == 2 && vz <= 0) { _dropPhase = 3; GD.Print($"DROP: from 1.00 m the ball rebounded to {height:F2} m"); }
        }
        if (_rollBall != null && !_rollDone && _elapsed > 1.3 && _rollBall.LinearVelocity.Length() < 0.01f)
        {
            _rollDone = true;
            GD.Print($"ROLL: from 3.0 m/s the ball travelled {ToField(_rollBall.GlobalPosition).Y - 1.0:F2} m in {_elapsed - 1:F1} s");
        }
    }
    /// <summary>
    /// Check for --demo=hopper, which needs no robot code: the simulator works the mechanisms itself.
    /// Spin up and shoot the preload at the hub with the intake jostling, feed loose fuel to the
    /// intake until the hopper will take no more, then shoot all of that.
    /// </summary>
    private ScreamSim.Core.Net.OutFrame HopperTest(double delta)
    {
        _testFrame ??= new ScreamSim.Core.Net.OutFrame(_session.Layout);
        _testFrame.Seq++;
        double t = _elapsed - 1;
        bool shooting = (t > 0 && t < 7) || t > 14, intaking = t >= 7.5 && t < 13.5;
        double Volts(string roller, double value)
        {
            if (_session.Rollers.FirstOrDefault(r => r.Config.Name == roller) is not { } r) return 0;
            _testFrame.SetTalon(_config.MotorKey(r.Config.Motors[0]), value, 0);
            return r.Rps;
        }
        // Flywheel held at the speed the team's shot map gives for this distance; the feeder runs only while it is there.
        const double target = 48.5;
        // The rollers by what robot.json says they do, so the test runs on any robot.
        string flywheelName = _config.Shooters.FirstOrDefault()?.Flywheel ?? "flywheel", feederName = _config.Shooters.FirstOrDefault()?.Feeder ?? "indexer";
        string intakeName = _config.Intakes.FirstOrDefault()?.Roller ?? "intakeRoller", pivotName = _config.Intakes.FirstOrDefault()?.Requires?.Mechanism ?? "intakePivot";
        double rps = _session.Rollers.FirstOrDefault(r => r.Config.Name == flywheelName)?.Rps ?? 0;
        Volts(flywheelName, shooting ? Math.Clamp(target * 0.122 + 1.5 * (target - rps), -12, 12) : 0);
        bool feeding = shooting && t > 1.5 && Math.Abs(rps - target) < 1.5;
        _shootingFor = shooting && (feeding || _shootingFor > 0) ? _shootingFor + delta : 0;
        Volts(feederName, feeding ? 12 : 0);
        Volts(intakeName, intaking ? 9 : shooting ? 8 : 0);
        // The intake: down, and while shooting rocking between 24 and 56 degrees up as the robot's Jostle command does.
        if (_session.Mechanisms.FirstOrDefault(m => m.Name == pivotName) is { } pivot && t > 0)
        {
            double want = !_hopperStill && shooting && t > 2.9 && (t < 7 || t > 15.4) ? ((int)(t * 2) % 2 == 0 ? -56 : -24) * Math.PI / 180 : _hopperPivot;
            if (_hopperAgitate.Length > 1 && shooting && _shootingFor > 1)
            {
                int beat = (int)((_shootingFor - 1) / 0.4);
                want = beat % 2 == 1 ? _hopperAgitate[0] : _hopperAgitate[Math.Min(1 + beat / 2, _hopperAgitate.Length - 1)];
            }
            double step = Math.Clamp(want - pivot.Joint.Position, -4 * delta, 4 * delta);
            pivot.Joint.Position += step;
            pivot.Joint.Velocity = step / delta;
        }
        // Loose fuel rolled at the intake, ten a second.
        if (intaking && (int)(t * 10) != (int)((t - delta) * 10))
        {
            var body = ReadBody();
            var at = body.PointToField(new Vec3(0.95, (_fuelRandom.NextDouble() - 0.5) * 0.5, 0.08));
            AddFuel(FromField(at), FromField(body.Rotation * new Vec3(-1.5, 0, 0)));
        }
        double rate = shooting && _fuelHandler.Held > 0 ? 10 : 2;   // closely while it empties, to time it
        if ((int)(t * rate) != (int)((t - delta) * rate))
            GD.Print($"HOPPER: t={t:F1} held={_fuelHandler.Held} collected={_fuelHandler.Collected} shots={_fuelHandler.Shots} score={_blueScore} flywheel={rps:F1} pivot={(_session.Mechanisms.FirstOrDefault(m => m.Name == pivotName)?.Joint.Position ?? 0) * 180 / Math.PI:F0} loose near robot={_fuel.Count(p => p.Near && !p.Held && p.Transit == 0)} hingeError={_hingeError * 180 / Math.PI:F1}deg x={ReadBody().Position.X:F2}");
        if ((t > 24 && (int)(t / 4) != (int)((t - delta) / 4)) || (_log && (int)t != (int)(t - delta)))
            GD.Print("HOPPER: still held at " + string.Join("  ", _fuel.Where(p => p.Held).Select(p => $"({p.Rel.X:F2},{p.Rel.Y:F2},{p.Rel.Z:F2})")));
        return _testFrame;
    }
    private ScreamSim.Core.Net.OutFrame? _testFrame;
    private double _shootingFor;

    private RigidBody3D[]? _spinBalls;
    private readonly double[] _spinLanded = new double[2], _spinFurthest = new double[2];
    private readonly bool[] _spinDone = new bool[2];
    private RigidBody3D? _rollBall, _dropBall;
    private int _dropPhase;
    private bool _pileDone;
    private bool _rollDone;

    /// <summary>Clear the field and put every fuel back where it starts a match; the robot gets its preload.</summary>
    private void StageFuel()
    {
        if (Following && !_hostStaged) { Note("In a shared match the host puts the field back."); return; }
        foreach (var piece in _fuel) piece.Body.QueueFree();
        _fuel.Clear();
        _pieceById.Clear();
        _made = 0;
        _stagedFor = Net;
        if (Net is { IsHost: true }) { StageEpoch++; _owners.Clear(); }
        ResetScore();
        double d = _field?.FuelDiameterM ?? 0.15;
        // The preload sits in the hopper.
        var robot = _chassis.GlobalTransform;
        // With the load box given by hand, its grid is used as it is. Otherwise the pieces go wherever in the
        // hopper they are clear of the robot's solid parts: put inside a wall, they would be thrown out and the robot with them.
        var spots = _config.Hopper.LoadCenterM != null
            ? _config.Hopper.LoadPositions(d)
            : FreeSpots(d * (1 - PackedSquish), Math.Min(_config.Hopper.Preload, _config.Hopper.Capacity));   // packed in, as they will be
        foreach (var at in spots)
        {
            var piece = AddFuel(robot * ToGodot(at), _chassis.LinearVelocity);
            piece.Held = true;
            Pack(piece, true);
        }
        _fuelHandler.Held = _fuel.Count;
        if (_field == null) return;
        // Numbered in the order they are put down, which is the same on every computer with this field.
        uint number = 0;
        foreach (var stack in _field.Fuel)
            foreach (var at in stack.Positions(d))
                AddFuel(FieldToGodot(at.X, at.Y, d / 2 + 0.002), Vector3.Zero, ++number);
    }

    /// <summary>Places in the hopper for so many pieces, from the floor up: each clear of the robot's solid parts and of the ones already placed.</summary>
    private List<Vec3> FreeSpots(double diameter, int count)
    {
        var placed = new List<Vec3>();
        double[] c = _config.Hopper.CenterM, s = _config.Hopper.SizeM;
        const double step = 0.03;
        for (double z = c[2] - s[2] / 2; z <= c[2] + s[2] / 2 && placed.Count < count; z += step)
            for (double x = c[0] - s[0] / 2; x <= c[0] + s[0] / 2 && placed.Count < count; x += step)
                for (double y = c[1] - s[1] / 2; y <= c[1] + s[1] / 2 && placed.Count < count; y += step)
                {
                    var p = new Vec3(x, y, z);
                    if (placed.Any(q => (q - p).Length < diameter + 0.004) || !ClearOfRobot(p, diameter / 2 - 0.003)) continue;
                    placed.Add(p);
                }
        return placed;
    }

    /// <summary>True when a ball of this radius centred here, in the robot frame, touches none of the robot's colliders as the mechanisms now stand.</summary>
    private bool ClearOfRobot(Vec3 centre, double radius)
    {
        if (centre.Z - radius < _config.Chassis.DeckHeightM) return false;
        UpdateColliderJoints();
        return SunkInRobot(centre, radius).Depth <= 0;
    }

    /// <summary>
    /// How far a ball of this radius centred here, in the robot frame, is sunk into the robot's
    /// solid parts as the mechanisms now stand, metres (0 or less when it touches none), and the
    /// part it is deepest in. Call UpdateColliderJoints first.
    /// </summary>
    private (double Depth, string Part) SunkInRobot(Vec3 centre, double radius)
    {
        double worst = double.NegativeInfinity;
        string part = "";
        foreach (var c in AllColliders())
        {
            var pose = c.PoseAtZero();
            if (c.Body.Length > 0 && _model != null && _model.Bodies.Any(b => b.Name == c.Body))
                pose = _model.PoseInChassis(c.Body, _colliderJoints) * _model.ZeroPoseInChassis(c.Body).Inverse() * pose;
            var local = pose.Inverse().Apply(centre);
            double ex = Math.Abs(local.X) - c.SizeM[0] / 2, ey = Math.Abs(local.Y) - c.SizeM[1] / 2, ez = Math.Abs(local.Z) - c.SizeM[2] / 2;
            double dx = Math.Max(ex, 0), dy = Math.Max(ey, 0), dz = Math.Max(ez, 0);
            // Outside the box: the distance to it. Inside: how far in from the nearest face.
            double outside = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            double depth = outside > 0 ? radius - outside : radius - Math.Max(ex, Math.Max(ey, ez));
            if (depth > worst) { worst = depth; part = c.Name; }
        }
        return (worst, part);
    }

    /// <param name="id">The piece's number in a shared match; 0 for one this computer's robot brought or made, which gets a number of this computer's own.</param>
    private Piece AddFuel(Vector3 position, Vector3 velocity, uint id = 0)
    {
        var ball = new RigidBody3D
        {
            Mass = (float)(_field?.FuelMassKg ?? 0.215),
            PhysicsMaterialOverride = _fuelPhysics,
            CollisionLayer = LayerFuel,
            CollisionMask = LayerStructure | LayerGround | LayerRobot | LayerFuel,
            // Spin damping on carpet; StepFuel lowers it while the ball is in the air. What stops a rolling ball is the rolling resistance applied there too.
            AngularDampMode = RigidBody3D.DampMode.Replace,
            AngularDamp = 0.5f,
            LinearDampMode = RigidBody3D.DampMode.Replace,
            LinearDamp = 0,
            FreezeMode = RigidBody3D.FreezeModeEnum.Kinematic,
            Position = position,
            LinearVelocity = velocity,
        };
        var shape = new CollisionShape3D { Shape = _fuelShape };
        ball.AddChild(shape);
        ball.AddChild(new MeshInstance3D { Mesh = _fuelMesh, MaterialOverride = _fuelMaterial });
        _fuelRoot.AddChild(ball);
        var piece = new Piece { Body = ball, Shape = shape, Id = id };
        if (id == 0)
        {
            piece.Id = ScreamSim.Core.Shared.PieceState.FirstMadeBy(Net?.Id ?? 0) | (++_made & ScreamSim.Core.Shared.PieceState.MadeMask);
            piece.ClaimUntil = _elapsed + 1;
        }
        _pieceById[piece.Id] = piece;
        _fuel.Add(piece);
        return piece;
    }

    /// <summary>Take a ball out of the physics while a mechanism carries it, or give it back.</summary>
    private void Carry(Piece piece, bool carried, bool visible = true)
    {
        var ball = piece.Body;
        ball.Freeze = carried;
        ball.CollisionLayer = carried ? 0 : LayerFuel;
        ball.CollisionMask = carried ? 0 : LayerStructure | LayerGround | LayerRobot | LayerFuel;
        ball.Visible = visible;
    }

    /// <summary>Squeeze a ball that is packed in the robot, or let it spring back once it is out.</summary>
    private void Pack(Piece piece, bool packed)
    {
        piece.Packed = packed;
        piece.Shape.Shape = packed ? _packedShape : _fuelShape;
        piece.Body.PhysicsMaterialOverride = packed ? _packedPhysics : _fuelPhysics;
    }

    /// <summary>Let a thrown ball leave without clipping the robot it came out of.</summary>
    private void PassThroughRobot(Piece piece, bool pass)
    {
        foreach (var part in _mechColliders.Values.Cast<PhysicsBody3D>().Append(_chassis))
        {
            if (pass) piece.Body.AddCollisionExceptionWith(part);
            else piece.Body.RemoveCollisionExceptionWith(part);
        }
        // On its way out it is inside the shooter, where no other piece is: it does not touch the ones
        // in or on the robot, however high they are piled beside the exit.
        if (pass)
            foreach (var other in _fuel.Where(p => p != piece && p.Near && p.Transit == 0 && !p.Airborne && Math.Abs(p.Rel.X) < 1 && Math.Abs(p.Rel.Y) < 1 && p.Rel.Z > 0.12))
            {
                piece.Body.AddCollisionExceptionWith(other.Body);
                piece.Passing.Add(other.Body);
            }
        else
        {
            foreach (var other in piece.Passing.Where(IsInstanceValid)) piece.Body.RemoveCollisionExceptionWith(other);
            piece.Passing.Clear();
        }
        piece.Clear = pass ? 0.12 : 0;
    }

    /// <summary>One physics tick of everything that happens to fuel beyond rolling and bouncing.</summary>
    private void StepFuel(BodyState body, double delta)
    {
        MoveRobotColliders(delta);
        if (_field == null) return;
        double diameter = _field.FuelDiameterM, radius = diameter / 2, mass = _field.FuelMassKg;
        var toRobot = body.Rotation.Transpose();
        _fuelHandler.Step(delta);

        // Where every ball near the robot is, as the robot sees it, and which of them it is holding.
        int held = 0;
        foreach (var piece in _fuel)
        {
            if (piece.Gone || piece.RemoteCarried) { piece.Near = piece.Held = false; continue; }
            if (piece.Transit != 0) { held++; continue; }
            var offset = ToField(piece.Body.GlobalPosition) - body.Position;
            piece.Near = Math.Abs(offset.X) < 1.5 && Math.Abs(offset.Y) < 1.5 && Math.Abs(offset.Z) < 1.5;
            piece.Rel = piece.Near ? toRobot * offset : offset;
            piece.Held = piece.Near && _fuelHandler.InHopper(piece.Rel);
            if (piece.Held) held++;
            // A moment's grace on the way out, so a ball jostled at the hopper's rim does not swell and shrink.
            piece.Loose = piece.Held ? 0 : piece.Loose + delta;
            bool packed = piece.Held || (piece.Packed && piece.Loose < 0.25);
            if (packed != piece.Packed) Pack(piece, packed);
        }
        bool shoved = false;
        _fuelHandler.Held = held;

        // Beam breaks and range sensors: blocked while any piece overlaps the box they look at.
        _session.BlockedSensors.Clear();
        foreach (var sensor in _config.Sensors)
            foreach (var piece in _fuel)
            {
                if (!piece.Near || piece.Transit == 2) continue;
                var at = piece.Transit == 1 ? toRobot * (ToField(piece.Body.GlobalPosition) - body.Position) : piece.Rel;
                if (Math.Abs(at.X - sensor.CenterM[0]) > sensor.SizeM[0] / 2 + radius || Math.Abs(at.Y - sensor.CenterM[1]) > sensor.SizeM[1] / 2 + radius || Math.Abs(at.Z - sensor.CenterM[2]) > sensor.SizeM[2] / 2 + radius) continue;
                _session.BlockedSensors.Add(sensor.Name);
                break;
            }
        bool collecting = held < _fuelHandler.Capacity && _fuelHandler.AnyIntakeRunning;

        for (int i = _fuel.Count - 1; i >= 0; i--)
        {
            var piece = _fuel[i];
            var ball = piece.Body;
            if (piece.Gone || piece.RemoteCarried) continue;

            if (piece.Transit != 0)
            {
                piece.T += delta;
                double s = Math.Min(1, piece.T / Math.Max(piece.Duration, 1e-3));
                if (s < 1)
                {
                    // Carried: up and over on the way in, out of sight on the way through the shooter.
                    var along = piece.From + (piece.To - piece.From) * s + new Vec3(0, 0, piece.Transit == 1 ? 0.06 * Math.Sin(Math.PI * s) : 0);
                    ball.GlobalPosition = FromField(body.PointToField(along));
                    continue;
                }
                var end = body.PointToField(piece.To);
                if (piece.Transit == 2)
                {
                    // The flywheel throws it, on top of the robot's own motion.
                    var shot = _fuelHandler.Launch(piece.Shooter, mass, piece.Across, diameter);
                    piece.EndSpin = shot.Spin;
                    end = body.PointToField(shot.Exit);
                    piece.EndVelocity = shot.Velocity;
                    PassThroughRobot(piece, true);
                    if (piece.Packed) Pack(piece, false);
                }
                Carry(piece, false);
                ball.GlobalPosition = FromField(end);
                ball.LinearVelocity = FromField(body.VelocityAt(end) + body.Rotation * piece.EndVelocity);
                ball.AngularVelocity = piece.Transit == 2 ? FromField(body.Rotation * piece.EndSpin) : Vector3.Zero;
                piece.Held = piece.Transit == 1;
                piece.Transit = 0;
                continue;
            }
            if (piece.Clear > 0 && (piece.Clear -= delta) <= 0) PassThroughRobot(piece, false);

            if (piece.Held)
            {
                // A feeder that is turning takes the ball in its mouth.
                bool fed = false;
                for (int k = 0; k < _config.Shooters.Count && !fed; k++)
                {
                    if (!piece.Mine || !_fuelHandler.TryFeed(k, piece.Rel)) continue;
                    var shooter = _config.Shooters[k];
                    piece.Transit = 2;
                    piece.Shooter = k;
                    piece.T = 0;
                    piece.Duration = shooter.TransitSeconds;
                    piece.Across = piece.Rel.Y - shooter.FeedCenterM[1];
                    piece.From = piece.To = new Vec3(shooter.ExitM[0], shooter.ExitM[1], shooter.ExitM[2]);
                    Carry(piece, true, visible: false);
                    fed = true;
                }
                if (fed) continue;

                // Floor rollers and the like drag the ball toward their own surface speed, as hard
                // as their grip allows, and the robot feels the same force the other way.
                var at = ToField(ball.GlobalPosition);
                // A roller grips by what presses the ball onto it: its own weight and that of the pile standing on it.
                double top = piece.Rel.Z;
                foreach (var o in _fuel)
                {
                    if (!o.Held || o.Transit != 0 || o.Rel.Z <= top) continue;
                    double ox = o.Rel.X - piece.Rel.X, oy = o.Rel.Y - piece.Rel.Y;
                    if (ox * ox + oy * oy < diameter * diameter) top = o.Rel.Z;
                }
                double load = 1 + (top - piece.Rel.Z) / (diameter * 0.8);
                if (_fuelHandler.Convey(piece.Rel, toRobot * (ToField(ball.LinearVelocity) - body.VelocityAt(at)), load) is { } carried)
                {
                    var force = FromField(body.Rotation * (carried * mass));
                    // Through the ball's centre, not its underside: pulled by its underside a rigid ball
                    // digs in at every lip in the floor, where a foam one rides over.
                    var under = -_chassis.GlobalTransform.Basis.Y * _fuelShape.Radius;
                    ball.Sleeping = false;
                    ball.ApplyCentralForce(force);
                    _chassis.ApplyForce(-force, FromField(at - body.Position) + under);
                }
                continue;
            }

            // The intake: a ball on the floor in its zone is lifted into the hopper, if there is room where it lands.
            if (collecting && piece.Mine && piece.Near && _fuelHandler.IntakeFor(piece.Rel) is { } intake)
            {
                double y = Math.Clamp(piece.Rel.Y, intake.CenterM[1] - intake.SizeM[1] / 2 + radius, intake.CenterM[1] + intake.SizeM[1] / 2 - radius);
                Vec3? landing = null;
                for (int level = 0; level < 2 && landing == null; level++)
                {
                    var spot = new Vec3(intake.DeliverM[0], y, intake.DeliverM[1] + level * (diameter + 0.005));
                    if (!_fuel.Any(o => (o.Transit == 1 && (o.To - spot).Length < diameter) || (o.Transit == 0 && o.Held && (o.Rel - spot).Length < diameter * 0.97)))
                        landing = spot;
                }
                if (landing is { } to)
                {
                    _fuelHandler.Collect();
                    piece.Transit = 1;
                    piece.T = 0;
                    piece.Duration = intake.TransitSeconds;
                    piece.From = piece.Rel;
                    piece.To = to;
                    piece.EndVelocity = new Vec3(intake.DeliverVelocityM[0], intake.DeliverVelocityM[1], intake.DeliverVelocityM[2]);
                    Carry(piece, true);
                    collecting = _fuelHandler.Held < _fuelHandler.Capacity;
                    continue;
                }
                // Nowhere to put it: the intake keeps shoving, which packs what is already inside further in.
                if (!shoved)
                {
                    shoved = true;
                    var into = new Vec3(intake.DeliverVelocityM[0], intake.DeliverVelocityM[1], intake.DeliverVelocityM[2]);
                    if (into.Length > 1e-6)
                    {
                        var push = FromField(body.Rotation * into.Normalized()) * IntakePush;
                        foreach (var o in _fuel)
                        {
                            if (o.Transit != 0 || !o.Held || Math.Abs(o.Rel.X - intake.DeliverM[0]) > diameter || Math.Abs(o.Rel.Z - intake.DeliverM[1]) > diameter * 1.6) continue;
                            o.Body.Sleeping = false;
                            o.Body.ApplyCentralForce(push);
                            _chassis.ApplyCentralForce(-push);
                        }
                    }
                }
            }
            if (piece.Near) KeepFromUnderFrame(piece, body, mass);
            if (ball.Sleeping) continue;

            var p = ToField(ball.GlobalPosition);
            // A ball that left the building.
            if (p.Z < -1) { if (piece.Mine) RemoveFuel(i); continue; }

            // The hubs: a ball that reaches the floor of the throat scores and rolls back out of an exit.
            // In a shared match only the computer simulating the piece counts it, so it is counted once.
            foreach (var goal in _field.Goals)
            {
                if (!piece.Mine || !goal.Scores(p, radius)) continue;
                Scored(goal.Alliance == "red");
                if (goal.ExitsM.Length == 0) { RemoveFuel(i); break; }
                var exit = goal.ExitsM[_fuelRandom.Next(goal.ExitsM.Length)];
                ball.GlobalPosition = FieldToGodot(exit[0], exit[1], exit[2]);
                double jitter = 0.7 + 0.6 * _fuelRandom.NextDouble();
                ball.LinearVelocity = FromField(new Vec3(goal.ExitVelocityM[0] * jitter, goal.ExitVelocityM[1] * jitter + (_fuelRandom.NextDouble() - 0.5) * 0.6, goal.ExitVelocityM[2]));
                ball.AngularVelocity = Vector3.Zero;
                break;
            }
            if (i >= _fuel.Count || _fuel[i] != piece) continue;

            // Air drag matters to a light foam ball: it takes a tenth or more off a long shot.
            var v = ball.LinearVelocity;
            bool onCarpet = p.Z - _field.SurfaceHeight(p.X, p.Y) < radius * 1.2;
            // Spin dies slowly in the air, so a shot still has its backspin when it lands; carpet takes it away much faster.
            if (piece.Airborne == onCarpet) { piece.Airborne = !onCarpet; ball.AngularDamp = onCarpet ? 0.5f : 0.1f; }
            if (!onCarpet && v.LengthSquared() > 1)
                ball.ApplyCentralForce(FromField(Ballistics.Drag(ToField(v), diameter) + Ballistics.Magnus(ToField(v), ToField(ball.AngularVelocity), diameter)));

            // On carpet a ball rolls a long way: rolling resistance is small. What it cannot do is
            // keep creeping and nudging its neighbours for ever. Carpet pile grabs a slow ball, so
            // below SettleSpeed an extra drag grows as the ball slows, and a jostled pile comes to rest.
            if (onCarpet)
            {
                var along = new Vector3(v.X, 0, v.Z);
                float speed = along.Length();
                if (speed > 1e-3f)
                {
                    double rolling = RollingResistance * mass * Ballistics.Gravity / Math.Max(speed, 0.1);
                    double settling = speed < SettleSpeed ? SettleRate * mass * (1 - speed / SettleSpeed) : 0;
                    ball.ApplyCentralForce(-along * (float)(rolling + settling));
                }
            }

            // The physics engine rests a ball only when everything it touches, directly or through
            // other balls, can rest too, and a robot never does: one robot leaning on the pile kept
            // all of it awake for good. So a ball lying on the carpet that has not gone anywhere for
            // a while is put to rest here. Whatever then pushes it wakes it again.
            if (onCarpet && (ball.GlobalPosition - piece.RestAt).LengthSquared() < RestWithinM * RestWithinM && ball.AngularVelocity.LengthSquared() < 1)
            {
                piece.RestFor += delta;
                if (piece.RestFor > RestAfterS) ball.Sleeping = true;
            }
            else
            {
                piece.RestAt = ball.GlobalPosition;
                piece.RestFor = 0;
            }
        }
    }

    /// <summary>A ball on the carpet that stays within this distance, metres, for this long, seconds, is at rest.</summary>
    private const float RestWithinM = 0.005f;
    private const double RestAfterS = 0.5;

    private static readonly bool FuelDebugOn = OS.GetCmdlineUserArgs().Contains("--fuel-debug");
    private double _fuelDebugNext;

    /// <summary>For --fuel-debug: once a second, how many pieces the physics engine is still working on and which are sunk into the robot.</summary>
    private void FuelDebug(BodyState body)
    {
        if (!FuelDebugOn || _elapsed < _fuelDebugNext) return;
        _fuelDebugNext = _elapsed + 1;
        UpdateColliderJoints();
        var toRobot = body.Rotation.Transpose();
        double radius = _fuelShape.Radius;
        var sunk = new List<string>();
        var inside = new List<string>();
        foreach (var piece in _fuel)
        {
            if (piece.Gone || piece.RemoteCarried || piece.Transit != 0 || !piece.Near) continue;
            var rel = toRobot * (ToField(piece.Body.GlobalPosition) - body.Position);
            var (depth, part) = SunkInRobot(rel, piece.Packed ? _packedShape.Radius : radius);
            if (depth > 0.02) sunk.Add($"{(piece.Held ? "held" : "loose")} ({rel.X:F2},{rel.Y:F2},{rel.Z:F2}) {depth * 1000:F0} mm into {part}");
            double[] bc = _config.Chassis.BumperCenterM, bs = _config.Chassis.BumperSizeM;
            if (!piece.Held && Math.Abs(rel.X - bc[0]) < bs[0] / 2 && Math.Abs(rel.Y - bc[1]) < bs[1] / 2 && rel.Z < 1.0) inside.Add($"({rel.X:F2},{rel.Y:F2},{rel.Z:F2}) {depth * 1000:F0} mm {part}");
        }
        int awake = _fuel.Count(p => !p.Body.Sleeping && !p.Body.Freeze), moving = _fuel.Count(p => !p.Body.Freeze && !p.Body.Sleeping && p.Body.LinearVelocity.Length() > 0.03f);
        var tilt = _chassis.GlobalTransform.Basis.Y.AngleTo(Vector3.Up) * 180 / Math.PI;
        GD.Print($"FUEL: t={_elapsed:F0} kept out {_keptOut} tilt {tilt:F1} held {_fuelHandler.Held} collected {_fuelHandler.Collected} [{string.Join(" ", _session.Mechanisms.Select(m => $"{m.Name} {m.Joint.Position:F2}"))}] awake {awake}, moving {moving}, fps {Engine.GetFramesPerSecond():F0}, robot at ({body.Position.X:F2},{body.Position.Y:F2}), sunk {sunk.Count}{(sunk.Count > 0 ? ": " + string.Join("; ", sunk.Take(6)) : "")}, in outline not hopper {inside.Count}{(inside.Count > 0 ? ": " + string.Join("; ", inside.Take(8)) : "")}");
    }

    private void RemoveFuel(int index)
    {
        if (Net != null) { MarkGone(_fuel[index]); return; }
        _pieceById.Remove(_fuel[index].Id);
        _fuel[index].Body.QueueFree();
        _fuel.RemoveAt(index);
    }

    private string FuelHud() =>
        (_config.Sensors.Count == 0 ? "" : "sensors   " + string.Join("   ", _config.Sensors.Select(s => $"{s.Name} {(_session.BlockedSensors.Contains(s.Name) ? "BLOCKED" : "clear")}")) + "\n") +
        $"fuel  hopper {_fuelHandler.Held}/{_fuelHandler.Capacity}   intake {(_fuelHandler.AnyIntakeRunning ? "collecting" : "off")}   " +
        $"shots {_fuelHandler.Shots}   score blue {_blueScore}  red {_redScore}   on field {_fuel.Count - _fuelHandler.Held}   (F restage)";
}
