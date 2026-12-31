package physics.collision.broadphase;

import physics.collision.broadphase.Broadphase.IBroadphase;
import physics.collision.broadphase.AABBGridBase.AABBGridBlock;
import physics.collision.broadphase.AABBGridBase.AABBGridScan;

class AABBGrid2D extends AABBGridBase implements IBroadphase {

	public function new( aabbInflate : Scalar, initSize : Int = 16 ) {
		super(aabbInflate, initSize, AABBGridBlock.CAP + 1);
	}

	@:generic
	public function walkTree<T : TreeVisitor>( visitor : T ) : Void {
		if( leafCount == 0 )
			return;
		var q = beginQuery(visitor);
		var scan = new AABBGridScan();
		if( !visitor.getQuery(q) )
			visitAll(visitor);
		else if( scan.begin(this, q) && visitBig(visitor, scan) ) {
			var mark = beginMarks(visitor);
			var go = true;
			var cy = scan.cy0;
			while( go && cy <= scan.cy1 ) {
				if( scan.row(this, q, cy) ) {
					var cx = scan.cx0;
					while( go && cx <= scan.cx1 ) {
						var b = blockAt(cx, cy);
						if( b != null ) {
							var p = cellPos(cx, cy), cells = b.cells;
							var off = cellStart(cells, p);
							go = visitRange(visitor, scan, mark, b, off, off + cellLength(cells, p), 1e30, false);
						}
						cx++;
					}
				}
				cy++;
			}
		}
		visitor.inUse = false;
	}
}
