// Run with: node --test tests/greyscale-compiler.test.cjs
const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function loadCompiler() {
  const html = fs.readFileSync(path.join(__dirname, '../tools/GreyScale_compiler.html'), 'utf8');
  const script = html.match(/<script>([\s\S]*?)<\/script>/)[1];
  const elements = {};
  class Element {
    constructor(id) { this.id = id; this.value = ''; this.checked = false; this.disabled = false; this.listeners = {}; this.files = []; this.textContent = ''; }
    addEventListener(type, cb) { this.listeners[type] = cb; }
    dispatch(type) { this.listeners[type]({ target: this }); }
    appendChild(option) { if (!this.value || option.selected) this.value = option.value; }
  }
  class Canvas extends Element {
    constructor(id) { super(id); this._width = 128; this._height = 64; this.reset(); }
    reset() { this.pixels = new Uint8ClampedArray(this._width * this._height * 4); }
    set width(v) { this._width = v; this.reset(); } get width() { return this._width; }
    set height(v) { this._height = v; this.reset(); } get height() { return this._height; }
    getContext() {
      const c = this;
      return {
        fillStyle: '', fillRect() { for (let i=0;i<c.pixels.length;i+=4) { c.pixels[i]=c.pixels[i+1]=c.pixels[i+2]=0; c.pixels[i+3]=255; } },
        drawImage(img) { for (let y=0;y<Math.min(c.height,img.naturalHeight);y++) for (let x=0;x<Math.min(c.width,img.naturalWidth);x++) { const i=(y*c.width+x)*4; c.pixels[i]=c.pixels[i+1]=c.pixels[i+2]=img.shade; c.pixels[i+3]=255; } },
        getImageData() { return { data: new Uint8ClampedArray(c.pixels) }; },
        createImageData(w,h) { return { data: new Uint8ClampedArray(w*h*4) }; },
        putImageData(img) { c.pixels.set(img.data); }
      };
    }
  }
  const ids = ['imgInput','sizeSelect','canvas','canvasOut1','canvasOut2','output','status','dimBadge','xorChk','xyChk','quantizeBtn','splitBtn','convertBtn','zrBtn','pbBtn','copyBtn'];
  for (const id of ids) elements[id] = id.startsWith('canvas') ? new Canvas(id) : new Element(id);
  elements.zrBtn.disabled = elements.pbBtn.disabled = true;
  const readers = [], images = [];
  class Reader { constructor() { readers.push(this); } readAsDataURL(file) { this.file = file; } finish() { this.onload({target:{result:this.file}}); } }
  class Image { constructor() { images.push(this); } set src(file) { this.shade=file.shade; this.naturalWidth=file.width; this.naturalHeight=file.height; } finish() { this.onload(); } }
  const document = { getElementById: id => elements[id], createElement: () => new Element('option') };
  vm.runInNewContext(script, { document, Image, FileReader: Reader, Uint8Array, Object, navigator: {} });
  function selectImage(file) { elements.imgInput.files=[file]; elements.imgInput.value='selected'; elements.imgInput.dispatch('change'); }
  function finish(index) { readers[index].finish(); images[index].finish(); }
  return { elements, readers, images, selectImage, finish };
}
const white = {shade:255,width:100,height:20};
const grey = {shade:80,width:10,height:10};

test('successive images, same file and format changes regenerate previews and invalidate exports', () => {
  const app=loadCompiler(), e=app.elements;
  app.selectImage(white); app.finish(0);
  assert.equal(e.canvas.pixels[0],255); assert.equal(e.canvasOut1.pixels[0],255);
  e.convertBtn.dispatch('click'); assert.equal(e.zrBtn.disabled,false); assert.match(e.output.value,/bitmap1_64x32/);
  app.selectImage(grey); assert.equal(e.zrBtn.disabled,true); assert.equal(e.output.value,''); app.finish(1);
  assert.equal(e.canvas.pixels[0],85); assert.equal(e.canvasOut1.pixels[0],255); assert.equal(e.canvasOut2.pixels[0],0);
  assert.equal(e.imgInput.value,'');
  app.selectImage(grey); app.finish(2); assert.equal(e.canvas.pixels[0],85);
  e.sizeSelect.value='96x16'; e.sizeSelect.dispatch('change');
  assert.equal(e.canvas.width,96); assert.equal(e.canvas.height,16); assert.equal(e.canvas.pixels[0],85);
  e.convertBtn.dispatch('click'); assert.match(e.output.value,/bitmap1_96x16/);
  e.sizeSelect.value='128x64'; e.sizeSelect.dispatch('change');
  assert.equal(e.canvas.width,128); assert.equal(e.canvas.pixels[0],85); assert.equal(e.zrBtn.disabled,true);
});

test('older loads cannot overwrite a newer image and format changes while loading apply to it', () => {
  const app=loadCompiler(), e=app.elements;
  app.selectImage(white); app.readers[0].finish();
  app.selectImage(grey); e.sizeSelect.value='96x16'; e.sizeSelect.dispatch('change');
  app.readers[1].finish(); app.images[1].finish(); app.images[0].finish();
  assert.equal(e.canvas.width,96); assert.equal(e.canvas.pixels[0],85);
});

test('image read failure is reported and previous compressed data is disabled', () => {
  const app=loadCompiler(), e=app.elements;
  app.selectImage(white); app.finish(0); e.convertBtn.dispatch('click');
  app.selectImage(grey); app.readers[1].onerror();
  assert.equal(e.status.textContent,'Failed to load image.'); assert.equal(e.pbBtn.disabled,true);
});
