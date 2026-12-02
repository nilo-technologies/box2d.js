// Runs the native pile (build/native/pile, built by `npm run test:native`) and compares its
// hash with the one the Wasm builds must step to.
import { execFileSync } from 'node:child_process';
import { PILE_HASH } from '../pileHash.mjs';

const hash = execFileSync( new URL( '../../build/native/pile', import.meta.url ).pathname, { encoding: 'utf8' } ).trim();
if ( hash !== PILE_HASH )
{
	console.log( `FAIL native pile: ${hash}, expected ${PILE_HASH}` );
	process.exit( 1 );
}
console.log( `ok   native pile: ${hash}` );
