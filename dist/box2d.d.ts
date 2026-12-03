// TypeScript bindings for emscripten-generated code.  Automatically generated at compile time.
interface WasmModule {
}

export type b2MotionLocks = {
  linearX: boolean,
  linearY: boolean,
  angularZ: boolean
};

export type b2WorldId = {
  index1: number,
  generation: number
};

export type b2BodyId = {
  index1: number,
  world0: number,
  generation: number
};

export type b2ShapeId = {
  index1: number,
  world0: number,
  generation: number
};

export type b2JointId = {
  index1: number,
  world0: number,
  generation: number
};

export type b2ChainId = {
  index1: number,
  world0: number,
  generation: number
};

export type b2Capacity = {
  staticShapeCount: number,
  dynamicShapeCount: number,
  staticBodyCount: number,
  dynamicBodyCount: number,
  contactCount: number,
  arenaByteCount: number
};

export type b2Version = {
  major: number,
  minor: number,
  revision: number
};

export type b2DynamicTree = {
  index1: number,
  generation: number
};

export type b2ContactId = {
  index1: number,
  world0: number,
  padding: number,
  generation: number
};

export type b2Filter = {
  categoryBits: bigint,
  maskBits: bigint,
  groupIndex: number
};

export type b2QueryFilter = {
  categoryBits: bigint,
  maskBits: bigint
};

export type b2Vec2 = [ number, number ];

export type b2AABB = {
  lowerBound: b2Vec2,
  upperBound: b2Vec2
};

export type b2Segment = {
  point1: b2Vec2,
  point2: b2Vec2
};

export type b2ChainSegment = {
  ghost1: b2Vec2,
  segment: b2Segment,
  ghost2: b2Vec2,
  chainId: number
};

export type b2Rot = [ number, number ];

export type b2Transform = {
  p: b2Vec2,
  q: b2Rot
};

export type b2CosSin = {
  cosine: number,
  sine: number
};

export type b2Plane = {
  normal: b2Vec2,
  offset: number
};

export type b2SurfaceMaterial = {
  friction: number,
  restitution: number,
  rollingResistance: number,
  tangentSpeed: number,
  userMaterialId: bigint,
  customColor: number
};

export type b2MassData = {
  mass: number,
  center: b2Vec2,
  rotationalInertia: number
};

export type b2Circle = {
  center: b2Vec2,
  radius: number
};

export type b2Capsule = {
  center1: b2Vec2,
  center2: b2Vec2,
  radius: number
};

export type b2RayCastInput = {
  origin: b2Vec2,
  translation: b2Vec2,
  maxFraction: number
};

export type b2CastOutput = {
  normal: b2Vec2,
  point: b2Vec2,
  fraction: number,
  iterations: number,
  hit: boolean
};

export type b2DistanceOutput = {
  pointA: b2Vec2,
  pointB: b2Vec2,
  normal: b2Vec2,
  distance: number,
  iterations: number,
  simplexCount: number
};

export type b2SegmentDistanceResult = {
  closest1: b2Vec2,
  closest2: b2Vec2,
  fraction1: number,
  fraction2: number,
  distanceSquared: number
};

export type b2RayResult = {
  shapeId: b2ShapeId,
  point: b2Vec2,
  normal: b2Vec2,
  fraction: number,
  nodeVisits: number,
  leafVisits: number,
  hit: boolean
};

export type b2ManifoldPoint = {
  anchorA: b2Vec2,
  anchorB: b2Vec2,
  separation: number,
  normalImpulse: number,
  tangentImpulse: number,
  totalNormalImpulse: number,
  normalVelocity: number,
  baseSeparation: number,
  id: number,
  persisted: boolean
};

export type b2LocalManifoldPoint = {
  point: b2Vec2,
  separation: number,
  id: number
};

export type b2Profile = {
  step: number,
  pairs: number,
  collide: number,
  solve: number,
  solverSetup: number,
  constraints: number,
  prepareConstraints: number,
  integrateVelocities: number,
  warmStart: number,
  solveImpulses: number,
  integratePositions: number,
  relaxImpulses: number,
  restitution: number,
  storeImpulses: number,
  splitIslands: number,
  transforms: number,
  sensorHits: number,
  jointEvents: number,
  hitEvents: number,
  refit: number,
  bullets: number,
  sleepIslands: number,
  sensors: number
};

export type b2WorldDef = {
  gravity: b2Vec2,
  restitutionThreshold: number,
  restitutionIterations: number,
  enableRestitutionPropagation: boolean,
  hitEventThreshold: number,
  contactHertz: number,
  contactDampingRatio: number,
  contactSpeed: number,
  maximumLinearSpeed: number,
  enableSleep: boolean,
  enableContinuous: boolean,
  capacity: b2Capacity
};

export type b2BodyDef = {
  type: number,
  position: b2Vec2,
  rotation: b2Rot,
  linearVelocity: b2Vec2,
  angularVelocity: number,
  linearDamping: number,
  angularDamping: number,
  gravityScale: number,
  sleepThreshold: number,
  safetyFactor: number,
  motionLocks: b2MotionLocks,
  enableSleep: boolean,
  isAwake: boolean,
  isBullet: boolean,
  isEnabled: boolean,
  allowFastRotation: boolean,
  enableContactRecycling: boolean
};

export type b2ShapeDef = {
  material: b2SurfaceMaterial,
  density: number,
  filter: b2Filter,
  enableCustomFiltering: boolean,
  isSensor: boolean,
  enableSensorEvents: boolean,
  enableContactEvents: boolean,
  enableHitEvents: boolean,
  enablePreSolveEvents: boolean,
  invokeContactCreation: boolean,
  updateBodyMass: boolean
};

export type b2ExplosionDef = {
  maskBits: bigint,
  position: b2Vec2,
  radius: number,
  falloff: number,
  impulsePerLength: number
};

export type b2JointDef = {
  bodyIdA: b2BodyId,
  bodyIdB: b2BodyId,
  localFrameA: b2Transform,
  localFrameB: b2Transform,
  forceThreshold: number,
  torqueThreshold: number,
  constraintHertz: number,
  constraintDampingRatio: number,
  drawScale: number,
  collideConnected: boolean
};

export type b2FilterJointDef = {
  base: b2JointDef
};

export type b2MoverJointDef = {
  base: b2JointDef,
  linearVelocity: b2Vec2,
  maxVelocityForce: b2Vec2
};

export type b2DistanceJointDef = {
  base: b2JointDef,
  length: number,
  enableSpring: boolean,
  lowerSpringForce: number,
  upperSpringForce: number,
  hertz: number,
  dampingRatio: number,
  enableLimit: boolean,
  minLength: number,
  maxLength: number,
  enableMotor: boolean,
  maxMotorForce: number,
  motorSpeed: number
};

export type b2MotorJointDef = {
  base: b2JointDef,
  linearVelocity: b2Vec2,
  maxVelocityForce: number,
  angularVelocity: number,
  maxVelocityTorque: number,
  linearHertz: number,
  linearDampingRatio: number,
  maxSpringForce: number,
  angularHertz: number,
  angularDampingRatio: number,
  maxSpringTorque: number
};

export type b2PogoJointDef = {
  base: b2JointDef,
  normal: b2Vec2,
  hertz: number,
  dampingRatio: number,
  restLength: number,
  maxTensionForce: number,
  maxCompressionForce: number,
  impulse: number,
  velocity: number
};

export type b2PrismaticJointDef = {
  base: b2JointDef,
  enableSpring: boolean,
  hertz: number,
  dampingRatio: number,
  targetTranslation: number,
  enableLimit: boolean,
  lowerTranslation: number,
  upperTranslation: number,
  enableMotor: boolean,
  maxMotorForce: number,
  motorSpeed: number
};

export type b2RevoluteJointDef = {
  base: b2JointDef,
  targetAngle: number,
  enableSpring: boolean,
  hertz: number,
  dampingRatio: number,
  enableLimit: boolean,
  lowerAngle: number,
  upperAngle: number,
  enableMotor: boolean,
  maxMotorTorque: number,
  motorSpeed: number
};

export type b2WeldJointDef = {
  base: b2JointDef,
  linearHertz: number,
  angularHertz: number,
  linearDampingRatio: number,
  angularDampingRatio: number
};

export type b2WheelJointDef = {
  base: b2JointDef,
  enableSpring: boolean,
  hertz: number,
  dampingRatio: number,
  enableLimit: boolean,
  lowerTranslation: number,
  upperTranslation: number,
  enableMotor: boolean,
  maxMotorTorque: number,
  motorSpeed: number
};

export type nilo_BuoyancyInput = {
  surfacePosition: b2Vec2,
  surfaceNormal: b2Vec2,
  density: number,
  linearDamping: number,
  angularDamping: number,
  flowDirection: b2Rot,
  flowSpeed: number,
  mask: bigint,
  useTriggers: boolean
};

export type nilo_DrawOptions = {
  drawingBounds: b2AABB,
  forceScale: number,
  jointScale: number,
  drawShapes: boolean,
  drawJoints: boolean,
  drawJointExtras: boolean,
  drawBounds: boolean,
  drawMass: boolean,
  drawContacts: boolean,
  drawContactNormals: boolean,
  drawContactForces: boolean,
  drawContactFeatures: boolean,
  drawFrictionForces: boolean,
  drawGraphColors: boolean,
  drawIslands: boolean,
  drawChainNormals: boolean,
  drawAnchorA: boolean
};

export type b2Polygon = {
  vertices: b2Vec2[],
  normals: b2Vec2[],
  centroid: b2Vec2,
  radius: number,
  count: number
};

export type b2Hull = {
  points: b2Vec2[],
  count: number
};

export type b2ShapeProxy = {
  points: b2Vec2[],
  count: number,
  radius: number
};

export type b2ShapeCastInput = {
  proxy: b2ShapeProxy,
  translation: b2Vec2,
  maxFraction: number,
  canEncroach: boolean
};

export type b2ShapeCastPairInput = {
  proxyA: b2ShapeProxy,
  proxyB: b2ShapeProxy,
  transform: b2Transform,
  translationB: b2Vec2,
  maxFraction: number,
  canEncroach: boolean
};

export type b2DistanceInput = {
  proxyA: b2ShapeProxy,
  proxyB: b2ShapeProxy,
  transform: b2Transform,
  useRadii: boolean
};

export type b2Manifold = {
  normal: b2Vec2,
  rollingImpulse: number,
  points: b2ManifoldPoint[],
  pointCount: number
};

export type b2ContactData = {
  contactId: b2ContactId,
  shapeIdA: b2ShapeId,
  shapeIdB: b2ShapeId,
  manifold: b2Manifold
};

export type b2LocalManifold = {
  normal: b2Vec2,
  points: b2LocalManifoldPoint[],
  pointCount: number
};

export type b2Counters = {
  byteCount: number,
  bodyCount: number,
  shapeCount: number,
  contactCount: number,
  jointCount: number,
  islandCount: number,
  stackUsed: number,
  staticTreeHeight: number,
  treeHeight: number,
  taskCount: number,
  colorCounts: number[],
  awakeContactCount: number,
  recycledContactCount: number
};

export type b2ChainDef = {
  points: b2Vec2[],
  ghost1: b2Vec2,
  ghost2: b2Vec2,
  materials: b2SurfaceMaterial[],
  filter: b2Filter,
  isLoop: boolean,
  enableSensorEvents: boolean
};

interface EmbindModule {
  b2IsDoublePrecision(): boolean;
  b2IsAVX2Available(): boolean;
  b2World_EnableSleeping(worldId: b2WorldId, flag: boolean): void;
  b2World_IsSleepingEnabled(worldId: b2WorldId): boolean;
  b2World_EnableContinuous(worldId: b2WorldId, flag: boolean): void;
  b2World_IsContinuousEnabled(worldId: b2WorldId): boolean;
  b2World_EnableRestitutionPropagation(worldId: b2WorldId, flag: boolean): void;
  b2World_IsRestitutionPropagationEnabled(worldId: b2WorldId): boolean;
  b2World_EnableWarmStarting(worldId: b2WorldId, flag: boolean): void;
  b2World_IsWarmStartingEnabled(worldId: b2WorldId): boolean;
  b2World_EnableSSE2Fallback(worldId: b2WorldId, flag: boolean): void;
  b2World_RebuildStaticTree(worldId: b2WorldId): void;
  b2World_IsValid(id: b2WorldId): boolean;
  b2DestroyWorld(worldId: b2WorldId): void;
  nilo_World_EnableSurfaceMixing(worldId: b2WorldId, flag: boolean): void;
  nilo_World_SetContactFilterModes(worldId: b2WorldId, either: boolean, isolateGroups: boolean): void;
  b2DestroyBody(bodyId: b2BodyId): void;
  b2Body_ClearForces(bodyId: b2BodyId): void;
  b2Body_UpdateMassFromShapes(bodyId: b2BodyId): void;
  b2Body_IsAwake(bodyId: b2BodyId): boolean;
  b2Body_SetAwake(bodyId: b2BodyId, awake: boolean): void;
  b2Body_WakeTouching(bodyId: b2BodyId): void;
  b2Body_EnableSleeping(bodyId: b2BodyId, enableSleep: boolean): void;
  b2Body_IsSleepingEnabled(bodyId: b2BodyId): boolean;
  b2Body_IsEnabled(bodyId: b2BodyId): boolean;
  b2Body_Disable(bodyId: b2BodyId): void;
  b2Body_Enable(bodyId: b2BodyId): void;
  b2Body_SetBullet(bodyId: b2BodyId, flag: boolean): void;
  b2Body_IsBullet(bodyId: b2BodyId): boolean;
  b2Body_EnableContactRecycling(bodyId: b2BodyId, flag: boolean): void;
  b2Body_IsContactRecyclingEnabled(bodyId: b2BodyId): boolean;
  b2Body_EnableContactEvents(bodyId: b2BodyId, flag: boolean): void;
  b2Body_EnableHitEvents(bodyId: b2BodyId, flag: boolean): void;
  b2Body_GetWorld(bodyId: b2BodyId): b2WorldId;
  b2Body_SetMotionLocks(bodyId: b2BodyId, locks: b2MotionLocks): void;
  b2Body_GetMotionLocks(bodyId: b2BodyId): b2MotionLocks;
  b2Body_IsValid(id: b2BodyId): boolean;
  b2DestroyShape(shapeId: b2ShapeId, updateBodyMass: boolean): void;
  b2Shape_GetBody(shapeId: b2ShapeId): b2BodyId;
  b2Shape_GetWorld(shapeId: b2ShapeId): b2WorldId;
  b2Shape_IsSensor(shapeId: b2ShapeId): boolean;
  b2Shape_EnableSensorEvents(shapeId: b2ShapeId, flag: boolean): void;
  b2Shape_AreSensorEventsEnabled(shapeId: b2ShapeId): boolean;
  b2Shape_EnableContactEvents(shapeId: b2ShapeId, flag: boolean): void;
  b2Shape_AreContactEventsEnabled(shapeId: b2ShapeId): boolean;
  b2Shape_EnablePreSolveEvents(shapeId: b2ShapeId, flag: boolean): void;
  b2Shape_ArePreSolveEventsEnabled(shapeId: b2ShapeId): boolean;
  b2Shape_EnableHitEvents(shapeId: b2ShapeId, flag: boolean): void;
  b2Shape_AreHitEventsEnabled(shapeId: b2ShapeId): boolean;
  b2Shape_IsValid(id: b2ShapeId): boolean;
  b2DestroyJoint(jointId: b2JointId): void;
  b2Joint_GetBodyA(jointId: b2JointId): b2BodyId;
  b2Joint_GetBodyB(jointId: b2JointId): b2BodyId;
  b2Joint_GetWorld(jointId: b2JointId): b2WorldId;
  b2Joint_SetCollideConnected(jointId: b2JointId, shouldCollide: boolean): void;
  b2Joint_GetCollideConnected(jointId: b2JointId): boolean;
  b2Joint_WakeBodies(jointId: b2JointId): void;
  b2DistanceJoint_EnableSpring(jointId: b2JointId, enableSpring: boolean): void;
  b2DistanceJoint_IsSpringEnabled(jointId: b2JointId): boolean;
  b2DistanceJoint_EnableLimit(jointId: b2JointId, enableLimit: boolean): void;
  b2DistanceJoint_IsLimitEnabled(jointId: b2JointId): boolean;
  b2DistanceJoint_EnableMotor(jointId: b2JointId, enableMotor: boolean): void;
  b2DistanceJoint_IsMotorEnabled(jointId: b2JointId): boolean;
  b2PrismaticJoint_EnableSpring(jointId: b2JointId, enableSpring: boolean): void;
  b2PrismaticJoint_IsSpringEnabled(jointId: b2JointId): boolean;
  b2PrismaticJoint_EnableLimit(jointId: b2JointId, enableLimit: boolean): void;
  b2PrismaticJoint_IsLimitEnabled(jointId: b2JointId): boolean;
  b2PrismaticJoint_EnableMotor(jointId: b2JointId, enableMotor: boolean): void;
  b2PrismaticJoint_IsMotorEnabled(jointId: b2JointId): boolean;
  b2RevoluteJoint_EnableSpring(jointId: b2JointId, enableSpring: boolean): void;
  b2RevoluteJoint_IsSpringEnabled(jointId: b2JointId): boolean;
  b2RevoluteJoint_EnableLimit(jointId: b2JointId, enableLimit: boolean): void;
  b2RevoluteJoint_IsLimitEnabled(jointId: b2JointId): boolean;
  b2RevoluteJoint_EnableMotor(jointId: b2JointId, enableMotor: boolean): void;
  b2RevoluteJoint_IsMotorEnabled(jointId: b2JointId): boolean;
  b2WheelJoint_EnableSpring(jointId: b2JointId, enableSpring: boolean): void;
  b2WheelJoint_IsSpringEnabled(jointId: b2JointId): boolean;
  b2WheelJoint_EnableLimit(jointId: b2JointId, enableLimit: boolean): void;
  b2WheelJoint_IsLimitEnabled(jointId: b2JointId): boolean;
  b2WheelJoint_EnableMotor(jointId: b2JointId, enableMotor: boolean): void;
  b2WheelJoint_IsMotorEnabled(jointId: b2JointId): boolean;
  b2Joint_IsValid(id: b2JointId): boolean;
  b2DestroyChain(chainId: b2ChainId): void;
  b2Shape_GetParentChain(shapeId: b2ShapeId): b2ChainId;
  b2Chain_GetWorld(chainId: b2ChainId): b2WorldId;
  b2Chain_IsValid(id: b2ChainId): boolean;
  b2_staticBody: number;
  b2_kinematicBody: number;
  b2_dynamicBody: number;
  b2_circleShape: number;
  b2_capsuleShape: number;
  b2_segmentShape: number;
  b2_polygonShape: number;
  b2_chainSegmentShape: number;
  b2_distanceJoint: number;
  b2_filterJoint: number;
  b2_motorJoint: number;
  b2_moverJoint: number;
  b2_pogoJoint: number;
  b2_prismaticJoint: number;
  b2_revoluteJoint: number;
  b2_weldJoint: number;
  b2_wheelJoint: number;
  B2_MAX_POLYGON_VERTICES: number;
  NILO_CONTACT_STRIDE: number;
  b2World_GetMaxCapacity(worldId: b2WorldId): b2Capacity;
  b2GetVersion(): b2Version;
  b2DestroyDynamicTree(tree: b2DynamicTree): void;
  b2DynamicTree_IsValid(tree: b2DynamicTree): boolean;
  b2World_SetRestitutionIterations(worldId: b2WorldId, iterations: number): void;
  b2World_GetRestitutionIterations(worldId: b2WorldId): number;
  b2World_GetAwakeBodyCount(worldId: b2WorldId): number;
  b2World_GetWorkerCount(worldId: b2WorldId): number;
  b2Body_GetShapeCount(bodyId: b2BodyId): number;
  b2Body_GetJointCount(bodyId: b2BodyId): number;
  b2Body_GetContactCapacity(bodyId: b2BodyId): number;
  b2Shape_GetContactCapacity(shapeId: b2ShapeId): number;
  b2Shape_GetSensorCapacity(shapeId: b2ShapeId): number;
  b2Chain_GetSegmentCount(chainId: b2ChainId): number;
  b2Body_GetType(bodyId: b2BodyId): number;
  b2Body_SetType(bodyId: b2BodyId, type: number): void;
  b2Shape_GetType(shapeId: b2ShapeId): number;
  b2Joint_GetType(jointId: b2JointId): number;
  b2CreateDynamicTree(proxyCapacity: number): b2DynamicTree;
  b2DestroyTreeProxy(tree: b2DynamicTree, proxyId: number): void;
  b2DynamicTree_GetHeight(tree: b2DynamicTree): number;
  b2DynamicTree_GetProxyCount(tree: b2DynamicTree): number;
  b2Contact_IsValid(id: b2ContactId): boolean;
  b2DefaultFilter(): b2Filter;
  b2Shape_GetFilter(shapeId: b2ShapeId): b2Filter;
  b2Shape_SetFilter(shapeId: b2ShapeId, filter: b2Filter): void;
  b2DefaultQueryFilter(): b2QueryFilter;
  b2World_GetStateHash(worldId: b2WorldId): bigint;
  b2Shape_SetUserMaterial(shapeId: b2ShapeId, material: bigint): void;
  b2Shape_GetUserMaterial(shapeId: b2ShapeId): bigint;
  b2DynamicTree_SetCategoryBits(tree: b2DynamicTree, proxyId: number, categoryBits: bigint): void;
  b2DynamicTree_GetCategoryBits(tree: b2DynamicTree, proxyId: number): bigint;
  b2DynamicTree_GetUserData(tree: b2DynamicTree, proxyId: number): bigint;
  b2World_GetBounds(worldId: b2WorldId): b2AABB;
  b2IsValidAABB(aabb: b2AABB): boolean;
  b2Body_ComputeBounds(bodyId: b2BodyId): b2AABB;
  b2Shape_GetBounds(shapeId: b2ShapeId): b2AABB;
  b2CreateTreeProxy(tree: b2DynamicTree, aabb: b2AABB, categoryBits: bigint, userData: bigint): number;
  b2DynamicTree_MoveProxy(tree: b2DynamicTree, proxyId: number, aabb: b2AABB): void;
  b2DynamicTree_GetRootBounds(tree: b2DynamicTree): b2AABB;
  b2DynamicTree_GetProxyBounds(tree: b2DynamicTree, proxyId: number): b2AABB;
  b2Shape_SetSegment(shapeId: b2ShapeId, segment: b2Segment): void;
  b2Shape_GetSegment(shapeId: b2ShapeId): b2Segment;
  b2Shape_SetChainSegment(shapeId: b2ShapeId, chainSegment: b2ChainSegment): void;
  b2Shape_GetChainSegment(shapeId: b2ShapeId): b2ChainSegment;
  b2World_SetGravity(worldId: b2WorldId, gravity: b2Vec2): void;
  b2World_GetGravity(worldId: b2WorldId): b2Vec2;
  b2IsValidVec2(v: b2Vec2): boolean;
  b2IsValidPos(p: b2Vec2): boolean;
  b2Body_GetPosition(bodyId: b2BodyId): b2Vec2;
  b2Body_GetLocalPoint(bodyId: b2BodyId, worldPoint: b2Vec2): b2Vec2;
  b2Body_GetWorldPoint(bodyId: b2BodyId, localPoint: b2Vec2): b2Vec2;
  b2Body_GetLocalVector(bodyId: b2BodyId, worldVector: b2Vec2): b2Vec2;
  b2Body_GetWorldVector(bodyId: b2BodyId, localVector: b2Vec2): b2Vec2;
  b2Body_GetLinearVelocity(bodyId: b2BodyId): b2Vec2;
  b2Body_SetLinearVelocity(bodyId: b2BodyId, linearVelocity: b2Vec2): void;
  b2Body_GetLocalPointVelocity(bodyId: b2BodyId, localPoint: b2Vec2): b2Vec2;
  b2Body_GetWorldPointVelocity(bodyId: b2BodyId, worldPoint: b2Vec2): b2Vec2;
  b2Body_ApplyForce(bodyId: b2BodyId, force: b2Vec2, point: b2Vec2, wake: boolean): void;
  b2Body_ApplyForceToCenter(bodyId: b2BodyId, force: b2Vec2, wake: boolean): void;
  b2Body_ApplyLinearImpulse(bodyId: b2BodyId, impulse: b2Vec2, point: b2Vec2, wake: boolean): void;
  b2Body_ApplyLinearImpulseToCenter(bodyId: b2BodyId, impulse: b2Vec2, wake: boolean): void;
  b2Body_GetLocalCenter(bodyId: b2BodyId): b2Vec2;
  b2Body_GetWorldCenter(bodyId: b2BodyId): b2Vec2;
  b2Shape_TestPoint(shapeId: b2ShapeId, point: b2Vec2): boolean;
  b2Shape_GetClosestPoint(shapeId: b2ShapeId, target: b2Vec2): b2Vec2;
  b2Joint_GetConstraintForce(jointId: b2JointId): b2Vec2;
  b2MotorJoint_SetLinearVelocity(jointId: b2JointId, velocity: b2Vec2): void;
  b2MotorJoint_GetLinearVelocity(jointId: b2JointId): b2Vec2;
  b2MoverJoint_SetLinearVelocity(jointId: b2JointId, velocity: b2Vec2): void;
  b2MoverJoint_GetLinearVelocity(jointId: b2JointId): b2Vec2;
  b2MoverJoint_SetMaxVelocityForce(jointId: b2JointId, maxForce: b2Vec2): void;
  b2MoverJoint_GetMaxVelocityForce(jointId: b2JointId): b2Vec2;
  b2IsValidTransform(t: b2Transform): boolean;
  b2IsValidWorldTransform(t: b2Transform): boolean;
  b2Body_GetTransform(bodyId: b2BodyId): b2Transform;
  b2Joint_SetLocalFrameA(jointId: b2JointId, localFrame: b2Transform): void;
  b2Joint_GetLocalFrameA(jointId: b2JointId): b2Transform;
  b2Joint_SetLocalFrameB(jointId: b2JointId, localFrame: b2Transform): void;
  b2Joint_GetLocalFrameB(jointId: b2JointId): b2Transform;
  b2ComputeSegmentBounds(shape: b2Segment, transform: b2Transform): b2AABB;
  b2IsValidRot(q: b2Rot): boolean;
  b2ComputeRotationBetweenUnitVectors(v1: b2Vec2, v2: b2Vec2): b2Rot;
  b2Body_GetRotation(bodyId: b2BodyId): b2Rot;
  b2Body_SetTransform(bodyId: b2BodyId, position: b2Vec2, rotation: b2Rot): void;
  b2IsValidPlane(a: b2Plane): boolean;
  b2DefaultSurfaceMaterial(): b2SurfaceMaterial;
  b2Shape_GetSurfaceMaterial(shapeId: b2ShapeId): b2SurfaceMaterial;
  b2Shape_SetSurfaceMaterial(shapeId: b2ShapeId, material: b2SurfaceMaterial): void;
  b2Chain_GetSurfaceMaterial(chainId: b2ChainId, segmentIndex: number): b2SurfaceMaterial;
  b2Chain_SetAllSurfaceMaterials(chainId: b2ChainId, material: b2SurfaceMaterial): void;
  b2Chain_SetSurfaceMaterial(chainId: b2ChainId, material: b2SurfaceMaterial, segmentIndex: number): void;
  b2Body_SetMassData(bodyId: b2BodyId, massData: b2MassData): void;
  b2Body_GetMassData(bodyId: b2BodyId): b2MassData;
  b2Shape_ComputeMassData(shapeId: b2ShapeId): b2MassData;
  b2Shape_SetCircle(shapeId: b2ShapeId, circle: b2Circle): void;
  b2Shape_GetCircle(shapeId: b2ShapeId): b2Circle;
  b2ComputeCircleBounds(shape: b2Circle, transform: b2Transform): b2AABB;
  b2PointInCircle(shape: b2Circle, point: b2Vec2): boolean;
  b2Shape_SetCapsule(shapeId: b2ShapeId, capsule: b2Capsule): void;
  b2Shape_GetCapsule(shapeId: b2ShapeId): b2Capsule;
  b2ComputeCapsuleBounds(shape: b2Capsule, transform: b2Transform): b2AABB;
  b2PointInCapsule(shape: b2Capsule, point: b2Vec2): boolean;
  b2IsValidRay(input: b2RayCastInput): boolean;
  b2Shape_CastRay(shapeId: b2ShapeId, origin: b2Vec2, translation: b2Vec2): b2CastOutput;
  b2CastRayCircle(shape: b2Circle, input: b2RayCastInput): b2CastOutput;
  b2CastRayCapsule(shape: b2Capsule, input: b2RayCastInput): b2CastOutput;
  b2CastRaySegment(shape: b2Segment, input: b2RayCastInput, oneSided: boolean): b2CastOutput;
  b2ComputeSegmentDistance(p1: b2Vec2, q1: b2Vec2, p2: b2Vec2, q2: b2Vec2): b2SegmentDistanceResult;
  b2World_CastRayClosest(worldId: b2WorldId, origin: b2Vec2, translation: b2Vec2, filter: b2QueryFilter): b2RayResult;
  b2World_GetProfile(worldId: b2WorldId): b2Profile;
  b2DefaultWorldDef(): b2WorldDef;
  b2CreateWorld(def: b2WorldDef): b2WorldId;
  b2DefaultBodyDef(): b2BodyDef;
  b2CreateBody(worldId: b2WorldId, def: b2BodyDef): b2BodyId;
  b2DefaultShapeDef(): b2ShapeDef;
  b2CreateCircleShape(bodyId: b2BodyId, def: b2ShapeDef, circle: b2Circle): b2ShapeId;
  b2CreateSegmentShape(bodyId: b2BodyId, def: b2ShapeDef, segment: b2Segment): b2ShapeId;
  b2CreateChainSegmentShape(bodyId: b2BodyId, def: b2ShapeDef, chainSegment: b2ChainSegment): b2ShapeId;
  b2CreateCapsuleShape(bodyId: b2BodyId, def: b2ShapeDef, capsule: b2Capsule): b2ShapeId;
  b2DefaultExplosionDef(): b2ExplosionDef;
  b2World_Explode(worldId: b2WorldId, def: b2ExplosionDef): void;
  b2DefaultFilterJointDef(): b2FilterJointDef;
  b2CreateFilterJoint(worldId: b2WorldId, def: b2FilterJointDef): b2JointId;
  b2DefaultMoverJointDef(): b2MoverJointDef;
  b2CreateMoverJoint(worldId: b2WorldId, def: b2MoverJointDef): b2JointId;
  b2DefaultDistanceJointDef(): b2DistanceJointDef;
  b2CreateDistanceJoint(worldId: b2WorldId, def: b2DistanceJointDef): b2JointId;
  b2DefaultMotorJointDef(): b2MotorJointDef;
  b2CreateMotorJoint(worldId: b2WorldId, def: b2MotorJointDef): b2JointId;
  b2DefaultPogoJointDef(): b2PogoJointDef;
  b2CreatePogoJoint(worldId: b2WorldId, def: b2PogoJointDef): b2JointId;
  b2DefaultPrismaticJointDef(): b2PrismaticJointDef;
  b2CreatePrismaticJoint(worldId: b2WorldId, def: b2PrismaticJointDef): b2JointId;
  b2DefaultRevoluteJointDef(): b2RevoluteJointDef;
  b2CreateRevoluteJoint(worldId: b2WorldId, def: b2RevoluteJointDef): b2JointId;
  b2DefaultWeldJointDef(): b2WeldJointDef;
  b2CreateWeldJoint(worldId: b2WorldId, def: b2WeldJointDef): b2JointId;
  b2DefaultWheelJointDef(): b2WheelJointDef;
  b2CreateWheelJoint(worldId: b2WorldId, def: b2WheelJointDef): b2JointId;
  nilo_DefaultBuoyancyInput(): nilo_BuoyancyInput;
  nilo_DefaultDrawOptions(): nilo_DrawOptions;
  b2World_SetRestitutionThreshold(worldId: b2WorldId, value: number): void;
  b2World_GetRestitutionThreshold(worldId: b2WorldId): number;
  b2World_SetHitEventThreshold(worldId: b2WorldId, value: number): void;
  b2World_GetHitEventThreshold(worldId: b2WorldId): number;
  b2World_SetContactTuning(worldId: b2WorldId, hertz: number, dampingRatio: number, pushSpeed: number): void;
  b2World_SetContactRecycleDistance(worldId: b2WorldId, recycleDistance: number): void;
  b2World_GetContactRecycleDistance(worldId: b2WorldId): number;
  b2World_SetMaxLinearSpeed(worldId: b2WorldId, maximumLinearSpeed: number): void;
  b2World_GetMaxLinearSpeed(worldId: b2WorldId): number;
  b2IsValidFloat(a: number): boolean;
  b2Atan2(y: number, x: number): number;
  b2ComputeCosSin(radians: number): b2CosSin;
  b2GetLengthUnitsPerMeter(): number;
  b2Body_GetAngularVelocity(bodyId: b2BodyId): number;
  b2Body_SetAngularVelocity(bodyId: b2BodyId, angularVelocity: number): void;
  b2Body_SetTargetTransform(bodyId: b2BodyId, target: b2Transform, timeStep: number, wake: boolean): void;
  b2Body_ApplyTorque(bodyId: b2BodyId, torque: number, wake: boolean): void;
  b2Body_ApplyAngularImpulse(bodyId: b2BodyId, impulse: number, wake: boolean): void;
  b2Body_GetMass(bodyId: b2BodyId): number;
  b2Body_GetRotationalInertia(bodyId: b2BodyId): number;
  b2Body_SetLinearDamping(bodyId: b2BodyId, linearDamping: number): void;
  b2Body_GetLinearDamping(bodyId: b2BodyId): number;
  b2Body_SetAngularDamping(bodyId: b2BodyId, angularDamping: number): void;
  b2Body_GetAngularDamping(bodyId: b2BodyId): number;
  b2Body_SetGravityScale(bodyId: b2BodyId, gravityScale: number): void;
  b2Body_GetGravityScale(bodyId: b2BodyId): number;
  b2Body_SetSleepThreshold(bodyId: b2BodyId, sleepThreshold: number): void;
  b2Body_GetSleepThreshold(bodyId: b2BodyId): number;
  b2Body_SetSafetyFactor(bodyId: b2BodyId, safetyFactor: number): void;
  b2Body_GetSafetyFactor(bodyId: b2BodyId): number;
  b2Body_GetMinExtent(bodyId: b2BodyId): number;
  b2Body_GetMaxExtent(bodyId: b2BodyId): number;
  b2Body_GetMaxExtentFromOrigin(bodyId: b2BodyId): number;
  b2Shape_SetDensity(shapeId: b2ShapeId, density: number, updateBodyMass: boolean): void;
  b2Shape_GetDensity(shapeId: b2ShapeId): number;
  b2Shape_SetFriction(shapeId: b2ShapeId, friction: number): void;
  b2Shape_GetFriction(shapeId: b2ShapeId): number;
  b2Shape_SetRestitution(shapeId: b2ShapeId, restitution: number): void;
  b2Shape_GetRestitution(shapeId: b2ShapeId): number;
  b2Shape_ApplyWind(shapeId: b2ShapeId, wind: b2Vec2, drag: number, lift: number, wake: boolean): void;
  b2Joint_GetConstraintTorque(jointId: b2JointId): number;
  b2Joint_GetLinearSeparation(jointId: b2JointId): number;
  b2Joint_GetAngularSeparation(jointId: b2JointId): number;
  b2Joint_SetConstraintTuning(jointId: b2JointId, hertz: number, dampingRatio: number): void;
  b2Joint_SetForceThreshold(jointId: b2JointId, threshold: number): void;
  b2Joint_GetForceThreshold(jointId: b2JointId): number;
  b2Joint_SetTorqueThreshold(jointId: b2JointId, threshold: number): void;
  b2Joint_GetTorqueThreshold(jointId: b2JointId): number;
  b2DistanceJoint_SetRestLength(jointId: b2JointId, length: number): void;
  b2DistanceJoint_GetRestLength(jointId: b2JointId): number;
  b2DistanceJoint_SetSpringForceRange(jointId: b2JointId, lowerForce: number, upperForce: number): void;
  b2DistanceJoint_SetSpringHertz(jointId: b2JointId, hertz: number): void;
  b2DistanceJoint_SetSpringDampingRatio(jointId: b2JointId, dampingRatio: number): void;
  b2DistanceJoint_GetSpringHertz(jointId: b2JointId): number;
  b2DistanceJoint_GetSpringDampingRatio(jointId: b2JointId): number;
  b2DistanceJoint_GetSpringForce(jointId: b2JointId): number;
  b2DistanceJoint_SetLimits(jointId: b2JointId, minLength: number, maxLength: number): void;
  b2DistanceJoint_GetLowerLimit(jointId: b2JointId): number;
  b2DistanceJoint_GetUpperLimit(jointId: b2JointId): number;
  b2DistanceJoint_GetCurrentLength(jointId: b2JointId): number;
  b2DistanceJoint_SetTargetMotorSpeed(jointId: b2JointId, motorSpeed: number): void;
  b2DistanceJoint_GetTargetMotorSpeed(jointId: b2JointId): number;
  b2DistanceJoint_SetMaxMotorForce(jointId: b2JointId, force: number): void;
  b2DistanceJoint_GetMaxMotorForce(jointId: b2JointId): number;
  b2DistanceJoint_GetCurrentMotorForce(jointId: b2JointId): number;
  b2MotorJoint_SetAngularVelocity(jointId: b2JointId, velocity: number): void;
  b2MotorJoint_GetAngularVelocity(jointId: b2JointId): number;
  b2MotorJoint_SetMaxVelocityForce(jointId: b2JointId, maxForce: number): void;
  b2MotorJoint_GetMaxVelocityForce(jointId: b2JointId): number;
  b2MotorJoint_SetMaxVelocityTorque(jointId: b2JointId, maxTorque: number): void;
  b2MotorJoint_GetMaxVelocityTorque(jointId: b2JointId): number;
  b2MotorJoint_SetLinearHertz(jointId: b2JointId, hertz: number): void;
  b2MotorJoint_GetLinearHertz(jointId: b2JointId): number;
  b2MotorJoint_SetLinearDampingRatio(jointId: b2JointId, damping: number): void;
  b2MotorJoint_GetLinearDampingRatio(jointId: b2JointId): number;
  b2MotorJoint_SetAngularHertz(jointId: b2JointId, hertz: number): void;
  b2MotorJoint_GetAngularHertz(jointId: b2JointId): number;
  b2MotorJoint_SetAngularDampingRatio(jointId: b2JointId, damping: number): void;
  b2MotorJoint_GetAngularDampingRatio(jointId: b2JointId): number;
  b2MotorJoint_SetMaxSpringForce(jointId: b2JointId, maxForce: number): void;
  b2MotorJoint_GetMaxSpringForce(jointId: b2JointId): number;
  b2MotorJoint_SetMaxSpringTorque(jointId: b2JointId, maxTorque: number): void;
  b2MotorJoint_GetMaxSpringTorque(jointId: b2JointId): number;
  b2PogoJoint_SetRestLength(jointId: b2JointId, length: number): void;
  b2PogoJoint_GetRestLength(jointId: b2JointId): number;
  b2PogoJoint_SetSpringHertz(jointId: b2JointId, hertz: number): void;
  b2PogoJoint_GetSpringHertz(jointId: b2JointId): number;
  b2PogoJoint_SetSpringDampingRatio(jointId: b2JointId, dampingRatio: number): void;
  b2PogoJoint_GetSpringDampingRatio(jointId: b2JointId): number;
  b2PogoJoint_GetCurrentLength(jointId: b2JointId): number;
  b2PogoJoint_GetCurrentSpeed(jointId: b2JointId): number;
  b2PogoJoint_GetImpulse(jointId: b2JointId): number;
  b2PrismaticJoint_SetSpringHertz(jointId: b2JointId, hertz: number): void;
  b2PrismaticJoint_GetSpringHertz(jointId: b2JointId): number;
  b2PrismaticJoint_SetSpringDampingRatio(jointId: b2JointId, dampingRatio: number): void;
  b2PrismaticJoint_GetSpringDampingRatio(jointId: b2JointId): number;
  b2PrismaticJoint_SetTargetTranslation(jointId: b2JointId, translation: number): void;
  b2PrismaticJoint_GetTargetTranslation(jointId: b2JointId): number;
  b2PrismaticJoint_GetLowerLimit(jointId: b2JointId): number;
  b2PrismaticJoint_GetUpperLimit(jointId: b2JointId): number;
  b2PrismaticJoint_SetLimits(jointId: b2JointId, lower: number, upper: number): void;
  b2PrismaticJoint_SetTargetMotorSpeed(jointId: b2JointId, motorSpeed: number): void;
  b2PrismaticJoint_GetTargetMotorSpeed(jointId: b2JointId): number;
  b2PrismaticJoint_SetMaxMotorForce(jointId: b2JointId, force: number): void;
  b2PrismaticJoint_GetMaxMotorForce(jointId: b2JointId): number;
  b2PrismaticJoint_GetCurrentTranslation(jointId: b2JointId): number;
  b2PrismaticJoint_GetCurrentSpeed(jointId: b2JointId): number;
  b2PrismaticJoint_GetCurrentMotorForce(jointId: b2JointId): number;
  b2RevoluteJoint_SetSpringHertz(jointId: b2JointId, hertz: number): void;
  b2RevoluteJoint_GetSpringHertz(jointId: b2JointId): number;
  b2RevoluteJoint_SetSpringDampingRatio(jointId: b2JointId, dampingRatio: number): void;
  b2RevoluteJoint_GetSpringDampingRatio(jointId: b2JointId): number;
  b2RevoluteJoint_SetTargetAngle(jointId: b2JointId, angle: number): void;
  b2RevoluteJoint_GetTargetAngle(jointId: b2JointId): number;
  b2RevoluteJoint_GetLowerLimit(jointId: b2JointId): number;
  b2RevoluteJoint_GetUpperLimit(jointId: b2JointId): number;
  b2RevoluteJoint_SetLimits(jointId: b2JointId, lower: number, upper: number): void;
  b2RevoluteJoint_SetTargetMotorSpeed(jointId: b2JointId, motorSpeed: number): void;
  b2RevoluteJoint_GetTargetMotorSpeed(jointId: b2JointId): number;
  b2RevoluteJoint_SetMaxMotorTorque(jointId: b2JointId, torque: number): void;
  b2RevoluteJoint_GetMaxMotorTorque(jointId: b2JointId): number;
  b2RevoluteJoint_GetCurrentAngle(jointId: b2JointId): number;
  b2RevoluteJoint_GetCurrentSpeed(jointId: b2JointId): number;
  b2RevoluteJoint_GetCurrentMotorTorque(jointId: b2JointId): number;
  b2WeldJoint_SetLinearHertz(jointId: b2JointId, hertz: number): void;
  b2WeldJoint_GetLinearHertz(jointId: b2JointId): number;
  b2WeldJoint_SetLinearDampingRatio(jointId: b2JointId, dampingRatio: number): void;
  b2WeldJoint_GetLinearDampingRatio(jointId: b2JointId): number;
  b2WeldJoint_SetAngularHertz(jointId: b2JointId, hertz: number): void;
  b2WeldJoint_GetAngularHertz(jointId: b2JointId): number;
  b2WeldJoint_SetAngularDampingRatio(jointId: b2JointId, dampingRatio: number): void;
  b2WeldJoint_GetAngularDampingRatio(jointId: b2JointId): number;
  b2WheelJoint_SetSpringHertz(jointId: b2JointId, hertz: number): void;
  b2WheelJoint_GetSpringHertz(jointId: b2JointId): number;
  b2WheelJoint_SetSpringDampingRatio(jointId: b2JointId, dampingRatio: number): void;
  b2WheelJoint_GetSpringDampingRatio(jointId: b2JointId): number;
  b2WheelJoint_GetLowerLimit(jointId: b2JointId): number;
  b2WheelJoint_GetUpperLimit(jointId: b2JointId): number;
  b2WheelJoint_SetLimits(jointId: b2JointId, lower: number, upper: number): void;
  b2WheelJoint_SetTargetMotorSpeed(jointId: b2JointId, motorSpeed: number): void;
  b2WheelJoint_GetTargetMotorSpeed(jointId: b2JointId): number;
  b2WheelJoint_SetMaxMotorTorque(jointId: b2JointId, torque: number): void;
  b2WheelJoint_GetMaxMotorTorque(jointId: b2JointId): number;
  b2WheelJoint_GetCurrentMotorTorque(jointId: b2JointId): number;
  b2World_Step(worldId: b2WorldId, timeStep: number, subStepCount: number): void;
  b2World_CastMover(worldId: b2WorldId, mover: b2Capsule, translation: b2Vec2, filter: b2QueryFilter): number;
  b2ComputeCircleMass(shape: b2Circle, density: number): b2MassData;
  b2ComputeCapsuleMass(shape: b2Capsule, density: number): b2MassData;
  b2DynamicTree_GetAreaRatio(tree: b2DynamicTree): number;
  nilo_World_ApplyBuoyancy(worldId: b2WorldId, aabb: b2AABB, input: nilo_BuoyancyInput, timeStep: number): number;
  nilo_Body_ApplyBuoyancy(bodyId: b2BodyId, input: nilo_BuoyancyInput, timeStep: number): number;
  b2CreatePolygonShape(bodyId: b2BodyId, def: b2ShapeDef, polygon: b2Polygon): b2ShapeId;
  b2Shape_SetPolygon(shapeId: b2ShapeId, polygon: b2Polygon): void;
  b2Shape_GetPolygon(shapeId: b2ShapeId): b2Polygon;
  b2MakeSquare(halfWidth: number): b2Polygon;
  b2MakeBox(halfWidth: number, halfHeight: number): b2Polygon;
  b2MakeRoundedBox(halfWidth: number, halfHeight: number, radius: number): b2Polygon;
  b2MakeOffsetBox(halfWidth: number, halfHeight: number, center: b2Vec2, rotation: b2Rot): b2Polygon;
  b2MakeOffsetRoundedBox(halfWidth: number, halfHeight: number, center: b2Vec2, rotation: b2Rot, radius: number): b2Polygon;
  b2TransformPolygon(transform: b2Transform, polygon: b2Polygon): b2Polygon;
  b2ComputePolygonMass(shape: b2Polygon, density: number): b2MassData;
  b2ComputePolygonBounds(shape: b2Polygon, transform: b2Transform): b2AABB;
  b2PointInPolygon(shape: b2Polygon, point: b2Vec2): boolean;
  b2CastRayPolygon(shape: b2Polygon, input: b2RayCastInput): b2CastOutput;
  b2ValidateHull(hull: b2Hull): boolean;
  b2MakePolygon(hull: b2Hull, radius: number): b2Polygon;
  b2MakeOffsetPolygon(hull: b2Hull, position: b2Vec2, rotation: b2Rot): b2Polygon;
  b2MakeOffsetRoundedPolygon(hull: b2Hull, position: b2Vec2, rotation: b2Rot, radius: number): b2Polygon;
  b2CastShapeCircle(shape: b2Circle, input: b2ShapeCastInput): b2CastOutput;
  b2CastShapeCapsule(shape: b2Capsule, input: b2ShapeCastInput): b2CastOutput;
  b2CastShapeSegment(shape: b2Segment, input: b2ShapeCastInput): b2CastOutput;
  b2CastShapePolygon(shape: b2Polygon, input: b2ShapeCastInput): b2CastOutput;
  b2CastShape(input: b2ShapeCastPairInput): b2CastOutput;
  b2ComputeShapeDistance(input: b2DistanceInput): b2DistanceOutput;
  b2Contact_GetData(contactId: b2ContactId): b2ContactData;
  b2CollideCircles(circleA: b2Circle, circleB: b2Circle, xf: b2Transform): b2LocalManifold;
  b2CollideCapsuleAndCircle(capsuleA: b2Capsule, circleB: b2Circle, xf: b2Transform): b2LocalManifold;
  b2CollideSegmentAndCircle(segmentA: b2Segment, circleB: b2Circle, xf: b2Transform): b2LocalManifold;
  b2CollidePolygonAndCircle(polygonA: b2Polygon, circleB: b2Circle, xf: b2Transform): b2LocalManifold;
  b2CollideCapsules(capsuleA: b2Capsule, capsuleB: b2Capsule, xf: b2Transform): b2LocalManifold;
  b2CollideSegmentAndCapsule(segmentA: b2Segment, capsuleB: b2Capsule, xf: b2Transform): b2LocalManifold;
  b2CollidePolygonAndCapsule(polygonA: b2Polygon, capsuleB: b2Capsule, xf: b2Transform): b2LocalManifold;
  b2CollidePolygons(polygonA: b2Polygon, polygonB: b2Polygon, xf: b2Transform): b2LocalManifold;
  b2CollideSegmentAndPolygon(segmentA: b2Segment, polygonB: b2Polygon, xf: b2Transform): b2LocalManifold;
  b2World_GetCounters(worldId: b2WorldId): b2Counters;
  b2DefaultChainDef(): b2ChainDef;
  b2CreateChain(bodyId: b2BodyId, def: b2ChainDef): b2ChainId;
  nilo_World_StepAndRead(worldId: b2WorldId, timeStep: number, subStepCount: number, counts: Int32Array, outMoveIds: Int32Array, outMoveValues: Float32Array): number;
  nilo_World_SetCustomFilterCallback(worldId: b2WorldId, callback: nilo_CustomFilterFcn | null): void;
  nilo_World_SetPreSolveCallback(worldId: b2WorldId, callback: nilo_PreSolveFcn | null): void;
  b2World_GetContactTuning(worldId: b2WorldId): [hertz: number, dampingRatio: number, pushSpeed: number];
  b2Joint_GetConstraintTuning(jointId: b2JointId): [hertz: number, dampingRatio: number];
  b2DistanceJoint_GetSpringForceRange(jointId: b2JointId): [lowerForce: number, upperForce: number];
  b2ComputeHull(points: b2Vec2[]): b2Hull;
  b2MakeProxy(points: b2Vec2[], radius: number): b2ShapeProxy;
  b2MakeOffsetProxy(points: b2Vec2[], radius: number, position: b2Vec2, rotation: b2Rot): b2ShapeProxy;
  nilo_DynamicTree_OverlapAABB(out: Int32Array, tree: b2DynamicTree, aabb: b2AABB, maskBits: bigint): number;
  nilo_Body_GetShapes(out: Int32Array, bodyId: b2BodyId): number;
  nilo_Body_GetJoints(out: Int32Array, bodyId: b2BodyId): number;
  nilo_Chain_GetSegments(out: Int32Array, chainId: b2ChainId): number;
  nilo_Shape_GetSensorData(out: Int32Array, shapeId: b2ShapeId): number;
  nilo_Body_GetContactData(outIds: Int32Array, outValues: Float32Array, bodyId: b2BodyId): number;
  nilo_Shape_GetContactData(outIds: Int32Array, outValues: Float32Array, shapeId: b2ShapeId): number;
  nilo_Body_GetTransforms(out: Float32Array, ids: Int32Array): number;
  nilo_Body_GetVelocities(out: Float32Array, ids: Int32Array): number;
  nilo_Body_SetTransforms(ids: Int32Array, values: Float32Array): number;
  nilo_Body_SetVelocities(ids: Int32Array, values: Float32Array, mode: number): number;
  nilo_Body_ApplyForces(ids: Int32Array, values: Float32Array, wake: boolean): number;
  nilo_Body_ApplyForcesToCenter(ids: Int32Array, values: Float32Array, wake: boolean): number;
  nilo_Body_ApplyLinearImpulses(ids: Int32Array, values: Float32Array, wake: boolean): number;
  nilo_Body_ApplyLinearImpulsesToCenter(ids: Int32Array, values: Float32Array, wake: boolean): number;
  nilo_Body_ApplyTorques(ids: Int32Array, values: Float32Array, wake: boolean): number;
  nilo_Body_ApplyAngularImpulses(ids: Int32Array, values: Float32Array, wake: boolean): number;
  nilo_World_CreateBodies(outIds: Int32Array, worldId: b2WorldId, def: b2BodyDef, transforms: Float32Array): number;
  nilo_DestroyBodies(ids: Int32Array): number;
  nilo_DestroyShapes(ids: Int32Array, updateBodyMass: boolean): number;
  nilo_DestroyJoints(ids: Int32Array): number;
  nilo_Body_CreateCircleShapes(outIds: Int32Array, bodyId: b2BodyId, def: b2ShapeDef, values: Float32Array): number;
  nilo_Body_CreateCapsuleShapes(outIds: Int32Array, bodyId: b2BodyId, def: b2ShapeDef, values: Float32Array): number;
  nilo_Body_CreateSegmentShapes(outIds: Int32Array, bodyId: b2BodyId, def: b2ShapeDef, values: Float32Array): number;
  nilo_Body_CreatePolygonShapes(outIds: Int32Array, bodyId: b2BodyId, def: b2ShapeDef, counts: Int32Array, vertices: Float32Array, radii: Float32Array): number;
  nilo_Bodies_CreateCircleShapes(outIds: Int32Array, bodies: Int32Array, def: b2ShapeDef, values: Float32Array): number;
  nilo_Bodies_CreateCapsuleShapes(outIds: Int32Array, bodies: Int32Array, def: b2ShapeDef, values: Float32Array): number;
  nilo_Bodies_CreateSegmentShapes(outIds: Int32Array, bodies: Int32Array, def: b2ShapeDef, values: Float32Array): number;
  nilo_Bodies_CreatePolygonShapes(outIds: Int32Array, bodies: Int32Array, def: b2ShapeDef, counts: Int32Array, vertices: Float32Array, radii: Float32Array): number;
  nilo_World_GetEventCounts(out: Int32Array, worldId: b2WorldId): number;
  nilo_World_GetContactBeginEvents(out: Int32Array, worldId: b2WorldId): number;
  nilo_World_GetContactEndEvents(out: Int32Array, worldId: b2WorldId): number;
  nilo_World_GetContactHitEvents(outIds: Int32Array, outValues: Float32Array, worldId: b2WorldId): number;
  nilo_World_GetSensorBeginEvents(out: Int32Array, worldId: b2WorldId): number;
  nilo_World_GetSensorEndEvents(out: Int32Array, worldId: b2WorldId): number;
  nilo_World_GetJointEvents(out: Int32Array, worldId: b2WorldId): number;
  nilo_World_GetBodyMoveEvents(outIds: Int32Array, outTransforms: Float32Array, worldId: b2WorldId): number;
  nilo_World_OverlapAABB(out: Int32Array, worldId: b2WorldId, aabb: b2AABB, filter: b2QueryFilter): number;
  nilo_World_OverlapShape(out: Int32Array, worldId: b2WorldId, proxy: b2ShapeProxy, filter: b2QueryFilter): number;
  nilo_World_CastRay(outIds: Int32Array, outValues: Float32Array, worldId: b2WorldId, origin: b2Vec2, translation: b2Vec2, filter: b2QueryFilter, closest: boolean): number;
  nilo_World_CastShape(outIds: Int32Array, outValues: Float32Array, worldId: b2WorldId, proxy: b2ShapeProxy, translation: b2Vec2, filter: b2QueryFilter, closest: boolean): number;
  nilo_World_Draw(out: Float32Array, worldId: b2WorldId, options: nilo_DrawOptions): number;
}

/** Whether two shapes may touch; called for a new pair when either shape has enableCustomFiltering. */
export type nilo_CustomFilterFcn = (shapeIdA: b2ShapeId, shapeIdB: b2ShapeId) => boolean;
/** Whether a touching contact stays on for this step; called when both shapes have
 * enablePreSolveEvents. point is the first contact point in world space, midway between the two
 * surfaces; normal points from A to B; separation is that point's, negative when they overlap. */
export type nilo_PreSolveFcn = (shapeIdA: b2ShapeId, shapeIdB: b2ShapeId, point: b2Vec2, normal: b2Vec2, separation: number) => boolean;
/** What one instance may hold at once, and holds. */
export interface Box2DLimits {
  worlds: number;
  bodies: number;
  shapes: number;
  joints: number;
  trees: number;
  treeProxies: number;
}
/** For the embedding page or runtime, not for sandboxed code. */
export interface Box2DHost {
  /** Why the instance can no longer be used (a failed Box2D assertion, memory exhaustion or
   * another trap), or null. Every call on a retired instance throws; make a new instance. */
  readonly retired: string | null;
  /** Sets what the instance may hold at once; a limit left out keeps its value. A call that
   * would pass a limit throws and creates nothing. Defaults: 128 worlds (all Box2D holds), 65,536 bodies,
   * 131,072 shapes, 65,536 joints, 64 trees, 262,144 tree proxies. */
  setLimits(limits: Partial<Box2DLimits>): void;
  limits(): Box2DLimits;
  /** What the instance holds now. */
  counts(): Box2DLimits;
  /** The size of the instance's memory, which grows and never shrinks (1 GiB at most). */
  memoryBytes(): number;
  /** Box2D log lines dropped so far. A refused input is not dropped: its call throws. */
  droppedLogs(): number;
}
export type Box2DModule = WasmModule & EmbindModule & { readonly host: Box2DHost };
/** Each call makes a new instance with memory of its own. Options are passed on to Emscripten's module object. */
export default function Box2DFactory (options?: { [option: string]: unknown }): Promise<Box2DModule>;
