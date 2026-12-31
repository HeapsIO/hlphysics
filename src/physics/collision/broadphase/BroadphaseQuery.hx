package physics.collision.broadphase;

class BroadphaseQuery {
	public var isRay = false;
	@:packed public var box : AABB;
	@:packed public var origin : Vec3;
	@:packed public var dir : Vec3;
	@:packed public var halfExtent : Vec3;
	public var maxFraction = 0.;

	public function new() {}

	public inline function setBox( minX : Float, minY : Float, minZ : Float, maxX : Float, maxY : Float, maxZ : Float ) {
		isRay = false;
		box.min.set(minX, minY, minZ);
		box.max.set(maxX, maxY, maxZ);
	}

	public inline function setAABB( b : AABB ) {
		isRay = false;
		box.load(b);
	}

	public inline function setRay( origin : Vec3, dir : Vec3, maxFraction : Float, hx : Float, hy : Float, hz : Float ) {
		isRay = true;
		this.origin.load(origin);
		this.dir.load(dir);
		halfExtent.set(hx, hy, hz);
		this.maxFraction = maxFraction;
	}
}
