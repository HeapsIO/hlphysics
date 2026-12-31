package physics.collision.broadphase;

abstract class TreeVisitor {
	public var stack : hl.NativeArray<Int>;
	public var inUse : Bool;
	public var marks : hl.NativeArray<Int>;
	public var mark : Int;
	public var query : BroadphaseQuery;
	public abstract function visitNode( node : TreeNode ) : Bool;
	public abstract function visitBody( body : TreeNode ) : Bool;
	public function getQuery( q : BroadphaseQuery ) : Bool {
		return false;
	}
}
